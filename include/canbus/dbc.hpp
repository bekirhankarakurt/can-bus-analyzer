#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "canbus/frame.hpp"

namespace canbus {

enum class ByteOrder : std::uint8_t { LittleEndian, BigEndian };  ///< DBC @1 = Intel, @0 = Motorola
enum class Sign : std::uint8_t { Unsigned, Signed };

/// Inclusive raw-value interval of a parent multiplexor that selects a signal.
struct MultiplexRange {
  std::int64_t lo = 0;
  std::int64_t hi = 0;
};

struct Signal {
  std::string name;
  unsigned start_bit = 0;  ///< LSB for little endian, MSB for big endian (DBC convention)
  unsigned length = 1;
  ByteOrder byte_order = ByteOrder::LittleEndian;
  Sign sign = Sign::Unsigned;
  double factor = 1.0;
  double offset = 0.0;
  double minimum = 0.0;
  double maximum = 0.0;
  std::string unit;
  std::map<std::int64_t, std::string> value_names;  ///< raw value -> VAL_ description
  bool is_multiplexor = false;  ///< marked M or m<N>M: may select child signals
  /// Set for signals marked m<N> or m<N>M: the N written on the SG_ line.
  std::optional<std::int64_t> multiplex_value;
  /// Parent multiplexor name. Empty when the signal is not multiplexed.
  std::string multiplexor;
  /// Parent raw values that make this signal present. Empty when not multiplexed.
  /// SG_MUL_VAL_ fills these ranges; otherwise a multiplexed signal uses N-N.
  std::vector<MultiplexRange> multiplex_ranges;
};

struct Message {
  std::uint32_t id = 0;
  bool extended = false;
  std::string name;
  unsigned dlc = 0;
  std::string sender;
  std::vector<Signal> signals;
  std::optional<unsigned> cycle_ms;  ///< from BA_ "GenMsgCycleTime"
};

struct DecodedSignal {
  const Signal* signal = nullptr;
  double value = 0.0;
  /// Integer raw value before factor and offset. Unset when it does not fit in std::int64_t.
  std::optional<std::int64_t> raw;
};

/// Physical value = raw * factor + offset. Returns nullopt if the signal does not
/// fit inside `len` payload bytes.
[[nodiscard]] std::optional<double> decode_signal(const Signal& signal, const std::uint8_t* data,
                                                  std::size_t len);

/// Writes `physical` into the payload (rounded and clamped to the raw range).
/// Returns false, leaving `data` untouched, if the signal does not fit in `len` bytes.
[[nodiscard]] bool encode_signal(const Signal& signal, double physical, std::uint8_t* data,
                                 std::size_t len);

/// Declared [minimum, maximum] if set, otherwise the range the raw bits can represent.
[[nodiscard]] std::pair<double, double> physical_range(const Signal& signal);

/// The root multiplexor of `message` (the signal marked M), or nullptr if there is none.
[[nodiscard]] const Signal* find_multiplexor(const Message& message) noexcept;

/// Decodes every signal of `message` that fits in the frame payload. A multiplexed
/// signal is included only when its whole parent chain is selected: each parent is
/// present and its raw value lies in one of the child's ranges. A parent that does
/// not fit in the frame selects nothing below it.
[[nodiscard]] std::vector<DecodedSignal> decode_message(const Message& message,
                                                        const CanFrame& frame);

/// Description of `raw` in the signal value table, or nullptr when `raw` is not listed.
/// The pointer addresses storage inside `signal` and stays valid while that text is unchanged.
[[nodiscard]] const char* value_name(const Signal& signal, std::int64_t raw) noexcept;

/// "EngineSpeed=1500 rpm", or "Gear=3 (Drive)" when `raw` has a value-table name.
[[nodiscard]] std::string format_signal(const DecodedSignal& decoded);

class Database {
 public:
  /// Supports BO_, SG_ (both byte orders, signed/unsigned, factor/offset),
  /// simple and extended multiplexing (M, m<N>, m<N>M and SG_MUL_VAL_), VAL_
  /// value tables and BA_ "GenMsgCycleTime". VAL_TABLE_ definitions are ignored,
  /// as are VAL_ entries whose message or signal is unknown and SG_MUL_VAL_
  /// statements whose message id is unknown. Throws std::runtime_error with a
  /// line number on malformed input, including a multiplexed signal without a
  /// root multiplexor, a second root M, and invalid SG_MUL_VAL_ relationships.
  [[nodiscard]] static Database parse(std::istream& in);
  [[nodiscard]] static Database load(const std::string& path);

  [[nodiscard]] const Message* find(std::uint32_t id, bool extended) const noexcept;
  [[nodiscard]] const std::vector<Message>& messages() const noexcept { return messages_; }

 private:
  std::vector<Message> messages_;
  std::map<std::uint64_t, std::size_t> index_;
};

}  // namespace canbus
