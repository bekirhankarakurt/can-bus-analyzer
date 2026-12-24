#include "canbus/dbc.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <istream>
#include <map>
#include <optional>
#include <regex>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

#include "detail.hpp"

namespace canbus {
namespace {

constexpr std::uint64_t kExtendedFlag = 0x80000000ULL;

std::uint64_t key(std::uint32_t id, bool extended) {
  return id | (extended ? (1ULL << 32) : 0ULL);
}

// positions[i] = frame bit index holding bit i of the signal (0 = LSB).
// Returns false if any bit falls outside `total_bits`.
bool bit_positions(const Signal& s, std::size_t total_bits,
                   std::array<std::size_t, 64>& positions) {
  if (s.length == 0 || s.length > 64) {
    return false;
  }
  if (s.byte_order == ByteOrder::LittleEndian) {
    for (unsigned i = 0; i < s.length; ++i) {
      positions[i] = s.start_bit + i;
    }
  } else {
    // Motorola "sawtooth" numbering: walk from the MSB downwards, jumping to
    // bit 7 of the next byte after bit 0 of the current one.
    std::size_t pos = s.start_bit;
    for (unsigned i = s.length; i-- > 0;) {
      positions[i] = pos;
      pos = (pos % 8 == 0) ? pos + 15 : pos - 1;
    }
  }
  return std::all_of(positions.begin(), positions.begin() + s.length,
                     [total_bits](std::size_t p) { return p < total_bits; });
}

[[noreturn]] void fail(std::size_t line, const std::string& what) {
  throw std::runtime_error("DBC line " + std::to_string(line) + ": " + what);
}

double to_double(const std::string& text, std::size_t line) {
  char* end = nullptr;
  const double value = std::strtod(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !std::isfinite(value)) {
    fail(line, "invalid number '" + text + "'");
  }
  return value;
}

std::uint64_t to_unsigned(const std::string& text, std::uint64_t max, std::size_t line) {
  errno = 0;
  const unsigned long long value = std::strtoull(text.c_str(), nullptr, 10);
  if (errno == ERANGE || value > max) {
    fail(line, "value '" + text + "' out of range");
  }
  return value;
}

std::int64_t to_int64(std::string_view text, std::size_t line) {
  const std::string token(text);
  errno = 0;
  char* end = nullptr;
  const long long value = std::strtoll(token.c_str(), &end, 10);
  if (end == token.c_str() || *end != '\0' || errno == ERANGE) {
    fail(line, "invalid number '" + token + "'");
  }
  return static_cast<std::int64_t>(value);
}

bool starts_with(std::string_view text, std::string_view prefix) {
  return text.substr(0, prefix.size()) == prefix;
}

struct DecodedParts {
  double physical = 0.0;
  std::optional<std::int64_t> raw;
};

std::optional<DecodedParts> decode_parts(const Signal& signal, const std::uint8_t* data,
                                        std::size_t len) {
  std::array<std::size_t, 64> positions{};
  if (!bit_positions(signal, len * 8, positions)) {
    return std::nullopt;
  }
  std::uint64_t bits = 0;
  for (unsigned i = 0; i < signal.length; ++i) {
    const std::size_t p = positions[i];
    if (((data[p / 8] >> (p % 8)) & 1) != 0) {
      bits |= std::uint64_t{1} << i;
    }
  }
  DecodedParts out;
  if (signal.sign == Sign::Signed) {
    if (signal.length > 0 && signal.length < 64 && ((bits >> (signal.length - 1)) & 1) != 0) {
      bits |= ~std::uint64_t{0} << signal.length;
    }
    const auto signed_raw = static_cast<std::int64_t>(bits);
    out.raw = signed_raw;
    out.physical = static_cast<double>(signed_raw) * signal.factor + signal.offset;
  } else {
    out.physical = static_cast<double>(bits) * signal.factor + signal.offset;
    if (bits <= static_cast<std::uint64_t>(INT64_MAX)) {
      out.raw = static_cast<std::int64_t>(bits);
    }
  }
  return out;
}

// A definition may run until ';' on a later physical line. Semicolons inside
// quoted text, including \", do not end it.
std::string read_until_semicolon(std::istream& in, std::string text, std::size_t& line_no,
                                 std::size_t start_line, const char* kind) {
  auto finished = [](std::string_view body) {
    bool quoted = false;
    bool escaped = false;
    for (const char c : body) {
      if (quoted) {
        if (escaped) {
          escaped = false;
        } else if (c == '\\') {
          escaped = true;
        } else if (c == '"') {
          quoted = false;
        }
      } else if (c == '"') {
        quoted = true;
      } else if (c == ';') {
        return true;
      }
    }
    return false;
  };
  while (!finished(text)) {
    std::string more;
    if (!std::getline(in, more)) {
      fail(start_line, std::string("unterminated ") + kind + " definition");
    }
    ++line_no;
    text.push_back('\n');
    text += more;
  }
  return text;
}

// Parse-time multiplexing details of one message, checked once the file is read
// because an m<N> signal may precede its multiplexor.
struct MultiplexInfo {
  bool extended = false;
  std::vector<std::size_t> signal_lines;  // parallel to Message::signals
};

std::int64_t max_raw(const Signal& signal) {
  const unsigned bits = signal.sign == Sign::Signed ? signal.length - 1 : signal.length;
  return bits >= 63 ? INT64_MAX : (std::int64_t{1} << bits) - 1;
}

// Validates the multiplexing of `message` and returns how many signals were
// removed because extended multiplexing is not supported.
std::size_t resolve_multiplexing(Message& message, const MultiplexInfo& info) {
  const Signal* multiplexor = find_multiplexor(message);
  for (std::size_t i = 0; i < message.signals.size(); ++i) {
    const Signal& signal = message.signals[i];
    if (!signal.multiplex_value) {
      continue;
    }
    if (multiplexor == nullptr) {
      fail(info.signal_lines[i], "multiplexed signal '" + signal.name + "' in message '" +
                                     message.name + "' has no multiplexor");
    }
    // With extended multiplexing the value may refer to another multiplexor.
    if (!info.extended && *signal.multiplex_value > max_raw(*multiplexor)) {
      fail(info.signal_lines[i], "multiplexor '" + multiplexor->name + "' cannot hold value " +
                                     std::to_string(*signal.multiplex_value) + " of signal '" +
                                     signal.name + "'");
    }
  }
  if (!info.extended) {
    return 0;
  }
  const std::size_t before = message.signals.size();
  message.signals.erase(
      std::remove_if(message.signals.begin(), message.signals.end(),
                     [](const Signal& signal) { return signal.multiplex_value.has_value(); }),
      message.signals.end());
  return before - message.signals.size();
}

struct ValueDef {
  std::uint32_t id = 0;
  bool extended = false;
  std::string signal;
  std::map<std::int64_t, std::string> values;
};

struct Scan {
  std::string_view text;
  std::size_t i = 0;
  std::size_t line = 0;

  [[noreturn]] void error(const std::string& what) const { fail(line, what); }

  void skip() {
    while (i < text.size() && std::isspace(static_cast<unsigned char>(text[i])) != 0) {
      ++i;
    }
  }

  [[nodiscard]] bool consume(char expected) {
    if (i < text.size() && text[i] == expected) {
      ++i;
      return true;
    }
    return false;
  }
};

/// Returns nullopt for an environment-variable table (VAL_ <name> ...), which has
/// no message id and does not describe a signal.
std::optional<ValueDef> parse_val(std::string_view text, std::size_t line) {
  Scan scan{text, 0, line};
  if (text.size() < 4 || text.substr(0, 4) != "VAL_") {
    scan.error("malformed VAL_ definition");
  }
  scan.i = 4;
  scan.skip();
  const std::size_t id_begin = scan.i;
  while (scan.i < scan.text.size() &&
         std::isdigit(static_cast<unsigned char>(scan.text[scan.i])) != 0) {
    ++scan.i;
  }
  if (scan.i == id_begin) {
    if (scan.i < scan.text.size() &&
        (std::isalpha(static_cast<unsigned char>(scan.text[scan.i])) != 0 ||
         scan.text[scan.i] == '_')) {
      return std::nullopt;
    }
    scan.error("malformed VAL_ definition");
  }
  errno = 0;
  const std::uint64_t dbc_id = to_unsigned(
      std::string(scan.text.substr(id_begin, scan.i - id_begin)), 0xFFFFFFFFULL, line);
  scan.skip();
  const std::size_t name_begin = scan.i;
  if (scan.i < scan.text.size()) {
    const auto head = static_cast<unsigned char>(scan.text[scan.i]);
    if (std::isalpha(head) != 0 || scan.text[scan.i] == '_') {
      ++scan.i;
      while (scan.i < scan.text.size()) {
        const auto next = static_cast<unsigned char>(scan.text[scan.i]);
        if (std::isalnum(next) == 0 && scan.text[scan.i] != '_') {
          break;
        }
        ++scan.i;
      }
    }
  }
  if (scan.i == name_begin) {
    scan.error("malformed VAL_ definition");
  }
  ValueDef def;
  def.extended = (dbc_id & kExtendedFlag) != 0;
  def.id = static_cast<std::uint32_t>(dbc_id & kMaxExtendedId);
  def.signal = std::string(scan.text.substr(name_begin, scan.i - name_begin));
  for (;;) {
    scan.skip();
    if (scan.i >= scan.text.size() || scan.text[scan.i] == ';') {
      break;
    }
    const std::size_t num_begin = scan.i;
    if (scan.text[scan.i] == '+' || scan.text[scan.i] == '-') {
      ++scan.i;
    }
    const std::size_t digits = scan.i;
    while (scan.i < scan.text.size() &&
           std::isdigit(static_cast<unsigned char>(scan.text[scan.i])) != 0) {
      ++scan.i;
    }
    if (scan.i == digits) {
      scan.error("malformed VAL_ definition");
    }
    const std::int64_t raw =
        to_int64(scan.text.substr(num_begin, scan.i - num_begin), line);
    scan.skip();
    if (!scan.consume('"')) {
      scan.error("malformed VAL_ definition");
    }
    std::string description;
    bool closed = false;
    while (scan.i < scan.text.size()) {
      const char c = scan.text[scan.i++];
      if (c == '\\') {
        if (scan.i >= scan.text.size()) {
          scan.error("malformed VAL_ definition");
        }
        description.push_back(scan.text[scan.i++]);
      } else if (c == '"') {
        closed = true;
        break;
      } else {
        description.push_back(c);
      }
    }
    if (!closed) {
      scan.error("malformed VAL_ definition");
    }
    def.values.insert_or_assign(raw, std::move(description));
  }
  if (!scan.consume(';')) {
    scan.error("malformed VAL_ definition");
  }
  scan.skip();
  if (scan.i != scan.text.size()) {
    scan.error("malformed VAL_ definition");
  }
  return def;
}

}  // namespace

std::optional<double> decode_signal(const Signal& signal, const std::uint8_t* data,
                                    std::size_t len) {
  const auto parts = decode_parts(signal, data, len);
  if (!parts) {
    return std::nullopt;
  }
  return parts->physical;
}

bool encode_signal(const Signal& signal, double physical, std::uint8_t* data, std::size_t len) {
  std::array<std::size_t, 64> positions{};
  if (!bit_positions(signal, len * 8, positions)) {
    return false;
  }
  const double scaled = std::round((physical - signal.offset) / signal.factor);
  std::uint64_t raw = 0;
  if (!std::isnan(scaled)) {
    if (signal.sign == Sign::Signed) {
      const std::int64_t max = signal.length == 64
                                   ? INT64_MAX
                                   : (std::int64_t{1} << (signal.length - 1)) - 1;
      const std::int64_t min = -max - 1;
      std::int64_t clamped = 0;
      if (scaled >= static_cast<double>(max)) {
        clamped = max;
      } else if (scaled <= static_cast<double>(min)) {
        clamped = min;
      } else {
        clamped = static_cast<std::int64_t>(scaled);
      }
      raw = static_cast<std::uint64_t>(clamped);
    } else {
      const std::uint64_t max =
          signal.length == 64 ? ~std::uint64_t{0} : (std::uint64_t{1} << signal.length) - 1;
      if (scaled >= static_cast<double>(max)) {
        raw = max;
      } else if (scaled > 0.0) {
        raw = static_cast<std::uint64_t>(scaled);
      }
    }
  }
  for (unsigned i = 0; i < signal.length; ++i) {
    const std::size_t p = positions[i];
    const auto mask = static_cast<std::uint8_t>(1U << (p % 8));
    if (((raw >> i) & 1) != 0) {
      data[p / 8] = static_cast<std::uint8_t>(data[p / 8] | mask);
    } else {
      data[p / 8] = static_cast<std::uint8_t>(data[p / 8] & ~mask);
    }
  }
  return true;
}

std::pair<double, double> physical_range(const Signal& signal) {
  if (signal.minimum < signal.maximum) {
    return {signal.minimum, signal.maximum};
  }
  const int bits = static_cast<int>(signal.length);
  const double raw_min = signal.sign == Sign::Signed ? -std::ldexp(1.0, bits - 1) : 0.0;
  const double raw_max =
      signal.sign == Sign::Signed ? std::ldexp(1.0, bits - 1) - 1.0 : std::ldexp(1.0, bits) - 1.0;
  const double a = raw_min * signal.factor + signal.offset;
  const double b = raw_max * signal.factor + signal.offset;
  return {std::min(a, b), std::max(a, b)};
}

const Signal* find_multiplexor(const Message& message) noexcept {
  const auto it = std::find_if(message.signals.begin(), message.signals.end(),
                               [](const Signal& signal) { return signal.is_multiplexor; });
  return it == message.signals.end() ? nullptr : &*it;
}

std::vector<DecodedSignal> decode_message(const Message& message, const CanFrame& frame) {
  // Stays empty, selecting no multiplexed signal, if the frame is too short for the multiplexor.
  std::optional<std::int64_t> selected;
  if (const Signal* multiplexor = find_multiplexor(message)) {
    if (const auto parts = decode_parts(*multiplexor, frame.data.data(), frame.len)) {
      selected = parts->raw;
    }
  }
  std::vector<DecodedSignal> out;
  for (const Signal& signal : message.signals) {
    if (signal.multiplex_value && signal.multiplex_value != selected) {
      continue;
    }
    if (const auto parts = decode_parts(signal, frame.data.data(), frame.len)) {
      out.push_back(DecodedSignal{&signal, parts->physical, parts->raw});
    }
  }
  return out;
}

const char* value_name(const Signal& signal, std::int64_t raw) noexcept {
  const auto it = signal.value_names.find(raw);
  return it == signal.value_names.end() ? nullptr : it->second.c_str();
}

std::string format_signal(const DecodedSignal& decoded) {
  char number[32];
  std::snprintf(number, sizeof number, "%.6g", decoded.value);
  std::string text = decoded.signal->name + "=" + number;
  if (decoded.raw.has_value()) {
    if (const char* name = value_name(*decoded.signal, *decoded.raw)) {
      text += " (";
      text += name;
      text += ")";
    }
  }
  if (!decoded.signal->unit.empty()) {
    text += " " + decoded.signal->unit;
  }
  return text;
}

const Message* Database::find(std::uint32_t id, bool extended) const noexcept {
  const auto it = index_.find(key(id, extended));
  return it == index_.end() ? nullptr : &messages_[it->second];
}

Database Database::load(const std::string& path) {
  std::ifstream file(path);
  if (!file) {
    throw std::runtime_error("cannot open DBC file '" + path + "'");
  }
  return parse(file);
}

Database Database::parse(std::istream& in) {
  static const std::regex message_re(R"(^BO_\s+(\d+)\s+(\w+)\s*:\s*(\d+)\s+(\w+))");
  static const std::regex signal_re(
      R"re(^SG_\s+(\w+)\s*(?:m(\d+)(M)?|(M))?\s*:\s*(\d+)\|(\d+)@([01])([+-])\s*)re"
      R"re(\(\s*([^,\s]+)\s*,\s*([^)\s]+)\s*\)\s*\[\s*([^|\s]+)\s*\|\s*([^\]\s]+)\s*\]\s*)re"
      R"re("([^"]*)")re");
  static const std::regex cycle_re(R"(^BA_\s+"GenMsgCycleTime"\s+BO_\s+(\d+)\s+(\d+)\s*;)");
  static const std::regex extended_multiplex_re(
      R"(^SG_MUL_VAL_\s+(\d+)\s+\w+\s+\w+\s+\d+\s*-\s*\d+)");

  Database db;
  std::vector<MultiplexInfo> multiplexing;  // parallel to db.messages_
  std::string raw;
  std::size_t line_no = 0;
  while (std::getline(in, raw)) {
    ++line_no;
    const std::string line(detail::trim(raw));
    std::smatch m;

    if (starts_with(line, "BO_ ")) {
      if (!std::regex_search(line, m, message_re)) {
        fail(line_no, "malformed BO_ definition");
      }
      const std::uint64_t dbc_id = to_unsigned(m[1], 0xFFFFFFFFULL, line_no);
      Message message;
      message.extended = (dbc_id & kExtendedFlag) != 0;
      message.id = static_cast<std::uint32_t>(dbc_id & kMaxExtendedId);
      message.name = m[2];
      message.dlc = static_cast<unsigned>(to_unsigned(m[3], 64, line_no));
      message.sender = m[4];
      if (!is_valid_fd_length(message.dlc)) {
        fail(line_no, "invalid DLC " + std::to_string(message.dlc));
      }
      if (db.index_.count(key(message.id, message.extended)) != 0) {
        fail(line_no, "duplicate message id " + std::to_string(message.id));
      }
      db.index_[key(message.id, message.extended)] = db.messages_.size();
      db.messages_.push_back(std::move(message));
      multiplexing.emplace_back();
    } else if (starts_with(line, "SG_ ")) {
      if (db.messages_.empty()) {
        fail(line_no, "SG_ before any BO_");
      }
      if (!std::regex_search(line, m, signal_re)) {
        fail(line_no, "malformed SG_ definition");
      }
      Signal signal;
      signal.name = m[1];
      if (m[2].matched) {
        signal.multiplex_value = static_cast<std::int64_t>(
            to_unsigned(m[2], static_cast<std::uint64_t>(INT64_MAX), line_no));
      }
      signal.is_multiplexor = m[4].matched;
      signal.start_bit = static_cast<unsigned>(to_unsigned(m[5], 511, line_no));
      signal.length = static_cast<unsigned>(to_unsigned(m[6], 64, line_no));
      signal.byte_order = m[7] == "1" ? ByteOrder::LittleEndian : ByteOrder::BigEndian;
      signal.sign = m[8] == "-" ? Sign::Signed : Sign::Unsigned;
      signal.factor = to_double(m[9], line_no);
      signal.offset = to_double(m[10], line_no);
      signal.minimum = to_double(m[11], line_no);
      signal.maximum = to_double(m[12], line_no);
      signal.unit = m[13];
      if (signal.factor == 0.0) {
        fail(line_no, "signal '" + signal.name + "' has a zero factor");
      }
      std::array<std::size_t, 64> positions{};
      Message& message = db.messages_.back();
      if (!bit_positions(signal, std::size_t{message.dlc} * 8, positions)) {
        fail(line_no, "signal '" + signal.name + "' does not fit in message '" + message.name +
                          "' (" + std::to_string(message.dlc) + " bytes)");
      }
      if (signal.is_multiplexor && find_multiplexor(message) != nullptr) {
        fail(line_no, "signal '" + signal.name + "' is a second multiplexor in message '" +
                          message.name + "'");
      }
      MultiplexInfo& info = multiplexing.back();
      info.extended = info.extended || m[3].matched;
      info.signal_lines.push_back(line_no);
      message.signals.push_back(std::move(signal));
    } else if (starts_with(line, "SG_MUL_VAL_ ")) {
      if (!std::regex_search(line, m, extended_multiplex_re)) {
        fail(line_no, "malformed SG_MUL_VAL_ definition");
      }
      const std::uint64_t dbc_id = to_unsigned(m[1], 0xFFFFFFFFULL, line_no);
      const auto it = db.index_.find(key(static_cast<std::uint32_t>(dbc_id & kMaxExtendedId),
                                         (dbc_id & kExtendedFlag) != 0));
      if (it != db.index_.end()) {
        multiplexing[it->second].extended = true;
      }
    } else if (starts_with(line, "VAL_TABLE_") || starts_with(line, "VAL_")) {
      // VAL_TABLE_ is not applied; referenced tables are out of scope. The
      // definition can span lines, so it is consumed through its semicolon.
      const std::size_t start_line = line_no;
      const bool table = starts_with(line, "VAL_TABLE_");
      const std::string statement = read_until_semicolon(
          in, line, line_no, start_line, table ? "VAL_TABLE_" : "VAL_");
      if (!table) {
        std::optional<ValueDef> parsed = parse_val(statement, start_line);
        if (!parsed) {
          continue;
        }
        ValueDef& def = *parsed;
        const auto it = db.index_.find(key(def.id, def.extended));
        if (it == db.index_.end()) {
          continue;
        }
        auto& signals = db.messages_[it->second].signals;
        const auto signal = std::find_if(signals.begin(), signals.end(), [&](const Signal& item) {
          return item.name == def.signal;
        });
        if (signal != signals.end()) {
          signal->value_names = std::move(def.values);
        }
      }
    } else if (starts_with(line, "BA_ \"GenMsgCycleTime\"")) {
      if (std::regex_search(line, m, cycle_re)) {
        const std::uint64_t dbc_id = to_unsigned(m[1], 0xFFFFFFFFULL, line_no);
        const bool extended = (dbc_id & kExtendedFlag) != 0;
        const auto id = static_cast<std::uint32_t>(dbc_id & kMaxExtendedId);
        const auto it = db.index_.find(key(id, extended));
        if (it != db.index_.end()) {
          db.messages_[it->second].cycle_ms =
              static_cast<unsigned>(to_unsigned(m[2], 3600000, line_no));
        }
      }
    }
  }
  for (std::size_t i = 0; i < db.messages_.size(); ++i) {
    db.skipped_multiplexed_ += resolve_multiplexing(db.messages_[i], multiplexing[i]);
  }
  return db;
}

}  // namespace canbus
