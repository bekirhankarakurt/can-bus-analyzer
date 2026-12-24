#include "canbus/stats.hpp"

#include <algorithm>
#include <array>
#include <cstdio>
#include <stdexcept>

namespace canbus {
namespace {

std::uint64_t key(const CanFrame& f) { return f.id | (f.extended ? (1ULL << 32) : 0ULL); }

std::string id_text(std::uint32_t id, bool extended) {
  char buf[16];
  std::snprintf(buf, sizeof buf, extended ? "%08X" : "%03X", id);
  return buf;
}

// Counts the bits of a dynamically stuffed bit sequence and tracks its CRC-15. After five
// equal bits a complementary bit follows, which itself starts the next run. It is counted
// together with the bit after it, so a run that ends the sequence adds nothing until finish().
class StuffedBits {
 public:
  void push(bool bit) noexcept {
    finish();
    run_ = (run_ != 0 && bit == last_) ? run_ + 1 : 1;
    last_ = bit;
    ++count_;
    const bool feedback = bit != ((crc_ & 0x4000U) != 0);
    crc_ = (crc_ << 1U) & 0x7FFFU;
    if (feedback) {
      crc_ ^= 0x4599U;
    }
  }

  // Most significant bit first.
  void push(std::uint32_t value, unsigned width) noexcept {
    while (width-- > 0) {
      push(((value >> width) & 1U) != 0);
    }
  }

  // Adds the stuff bit that is due if the sequence ends with five equal bits.
  void finish() noexcept {
    if (run_ == 5) {
      ++count_;
      last_ = !last_;
      run_ = 1;
    }
  }

  [[nodiscard]] std::size_t count() const noexcept { return count_; }
  [[nodiscard]] std::uint32_t crc15() const noexcept { return crc_; }

 private:
  std::size_t count_ = 0;
  std::uint32_t crc_ = 0;
  unsigned run_ = 0;
  bool last_ = false;
};

// Start of frame and identifier, up to but excluding the RTR/RRS bit of extended frames
// and the RTR/RRS and IDE bits of standard frames.
void push_identifier(StuffedBits& bits, const CanFrame& frame) noexcept {
  bits.push(false);
  if (frame.extended) {
    bits.push(frame.id >> 18U, 11);
    bits.push(0b11U, 2);  // SRR, IDE
    bits.push(frame.id, 18);
  } else {
    bits.push(frame.id, 11);
  }
}

void push_payload(StuffedBits& bits, const CanFrame& frame, std::size_t len) noexcept {
  for (std::size_t i = 0; i < len; ++i) {
    bits.push(frame.data[i], 8);
  }
}

std::uint32_t fd_dlc(std::size_t len) noexcept {
  constexpr std::array<std::size_t, 7> kLongLengths{12, 16, 20, 24, 32, 48, 64};
  std::uint32_t dlc = 8;
  if (len <= dlc) {
    return static_cast<std::uint32_t>(len);
  }
  for (const std::size_t length : kLongLengths) {
    ++dlc;
    if (len <= length) {
      break;
    }
  }
  return dlc;
}

WireBits classical_bits(const CanFrame& frame) noexcept {
  const std::size_t len = std::min<std::size_t>(frame.len, 8);
  StuffedBits bits;
  push_identifier(bits, frame);
  bits.push(frame.rtr);
  bits.push(0U, 2);  // IDE and r0 (standard) or r1 and r0 (extended)
  bits.push(static_cast<std::uint32_t>(len), 4);
  push_payload(bits, frame, frame.rtr ? 0 : len);
  bits.push(bits.crc15(), 15);
  bits.finish();
  constexpr std::size_t kTrailer = 13;  // CRC delimiter, ACK slot and delimiter, EOF, IFS
  return {bits.count() + kTrailer, 0};
}

WireBits fd_bits(const CanFrame& frame) noexcept {
  const std::size_t len = std::min<std::size_t>(frame.len, kMaxDataLen);
  StuffedBits bits;
  push_identifier(bits, frame);
  if (frame.extended) {
    bits.push(0b010U, 3);  // RRS, FDF, res
  } else {
    bits.push(0b0010U, 4);  // RRS, IDE, FDF, res
  }
  bits.push(frame.brs);
  const std::size_t arbitration = bits.count();
  bits.push(frame.esi);
  bits.push(fd_dlc(len), 4);
  push_payload(bits, frame, len);
  // Dynamic stuffing ends with the payload. The CRC field holds a 4-bit stuff count and
  // CRC-17 or CRC-21, with a fixed stuff bit before it and after every fourth bit.
  const std::size_t crc_field = len <= 16 ? 27 : 32;
  // The rate switches inside the BRS bit and back inside the CRC delimiter. Counting the
  // first as nominal and the second as data is exact when both phases use the same sample point.
  const std::size_t data = bits.count() - arbitration + crc_field + 1;
  constexpr std::size_t kTrailer = 12;  // ACK slot and delimiter, EOF, IFS
  if (!frame.brs) {
    return {arbitration + data + kTrailer, 0};
  }
  return {arbitration + kTrailer, data};
}

}  // namespace

WireBits wire_bits(const CanFrame& frame) noexcept {
  return frame.fd ? fd_bits(frame) : classical_bits(frame);
}

StatsCollector::StatsCollector(std::uint32_t bitrate, std::uint32_t data_bitrate)
    : bitrate_(bitrate), data_bitrate_(data_bitrate) {
  if (bitrate == 0) {
    throw std::invalid_argument("bitrate must be greater than zero");
  }
  if (data_bitrate < bitrate) {
    throw std::invalid_argument("data bitrate must not be lower than the nominal bitrate");
  }
}

void StatsCollector::add(const CanFrame& frame) {
  if (frames_ == 0) {
    first_ = frame.timestamp;
  }
  last_ = std::max(last_, frame.timestamp);
  ++frames_;
  bytes_ += frame.rtr ? 0 : frame.len;
  const WireBits bits = wire_bits(frame);
  nominal_bits_ += bits.nominal;
  data_bits_ += bits.data;
  brs_frames_ += bits.data != 0 ? 1 : 0;
  Entry& entry = entries_[key(frame)];
  if (entry.count++ == 0) {
    entry.first = frame.timestamp;
  }
  entry.last = std::max(entry.last, frame.timestamp);
}

StatsSnapshot StatsCollector::snapshot() const {
  StatsSnapshot s;
  s.frames = frames_;
  s.bytes = bytes_;
  s.bitrate = bitrate_;
  s.data_bitrate = data_bitrate_;
  s.brs_frames = brs_frames_;
  s.duration_s = frames_ == 0 ? 0.0 : last_ - first_;
  if (s.duration_s > 0.0) {
    s.frames_per_s = static_cast<double>(frames_) / s.duration_s;
    const double busy_s = static_cast<double>(nominal_bits_) / static_cast<double>(bitrate_) +
                          static_cast<double>(data_bits_) / static_cast<double>(data_bitrate_);
    s.load_percent = 100.0 * busy_s / s.duration_s;
  }
  for (const auto& [k, entry] : entries_) {
    IdStats id;
    id.id = static_cast<std::uint32_t>(k & 0xFFFFFFFFULL);
    id.extended = (k >> 32) != 0;
    id.count = entry.count;
    if (entry.count > 1) {
      id.period_ms = 1000.0 * (entry.last - entry.first) / static_cast<double>(entry.count - 1);
    }
    s.ids.push_back(id);
  }
  return s;
}

std::string format_report(const StatsSnapshot& s) {
  char line[128];
  std::string out;
  std::snprintf(line, sizeof line, "Frames    %llu (%llu data bytes) in %.3f s, %.1f frames/s\n",
                static_cast<unsigned long long>(s.frames), static_cast<unsigned long long>(s.bytes),
                s.duration_s, s.frames_per_s);
  out += line;
  std::snprintf(line, sizeof line, "Bus load  %.2f %% of %u bit/s", s.load_percent, s.bitrate);
  out += line;
  if (s.brs_frames != 0) {
    std::snprintf(line, sizeof line, ", CAN FD data phase at %u bit/s", s.data_bitrate);
    out += line;
  }
  out += "\n\nID        Count  Period [ms]\n";
  for (const IdStats& id : s.ids) {
    std::snprintf(line, sizeof line, "%-8s %6llu  %11.3f\n", id_text(id.id, id.extended).c_str(),
                  static_cast<unsigned long long>(id.count), id.period_ms);
    out += line;
  }
  return out;
}

}  // namespace canbus
