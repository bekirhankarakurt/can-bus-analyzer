#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

#include "canbus/frame.hpp"

namespace canbus {

/// Bits a frame occupies on the wire, split by the bit rate they are sent at.
struct WireBits {
  std::size_t nominal = 0;
  std::size_t data = 0;  ///< CAN FD data phase; 0 unless the frame switches bit rate (BRS)
};

/// Exact length of an error-free frame from start of frame to the end of the 3-bit
/// interframe space, including the stuff bits its content causes. CAN FD frames follow
/// ISO 11898-1:2015 (stuff count and fixed stuff bits in the CRC field).
[[nodiscard]] WireBits wire_bits(const CanFrame& frame) noexcept;

struct IdStats {
  std::uint32_t id = 0;
  bool extended = false;
  std::uint64_t count = 0;
  double period_ms = 0.0;  ///< mean inter-arrival time; 0 with fewer than two frames
};

struct StatsSnapshot {
  std::uint64_t frames = 0;
  std::uint64_t bytes = 0;
  double duration_s = 0.0;  ///< last minus first frame timestamp
  double frames_per_s = 0.0;
  double load_percent = 0.0;
  std::uint32_t bitrate = 0;
  std::uint32_t data_bitrate = 0;
  std::uint64_t brs_frames = 0;  ///< CAN FD frames whose data phase uses data_bitrate
  std::vector<IdStats> ids;  ///< ascending by (extended, id)
};

class StatsCollector {
 public:
  /// Costs the data phase of bit-rate switched CAN FD frames at the nominal rate.
  /// Throws std::invalid_argument if bitrate is zero.
  explicit StatsCollector(std::uint32_t bitrate) : StatsCollector(bitrate, bitrate) {}

  /// Throws std::invalid_argument if bitrate is zero or data_bitrate is lower than bitrate.
  StatsCollector(std::uint32_t bitrate, std::uint32_t data_bitrate);

  void add(const CanFrame& frame);
  [[nodiscard]] StatsSnapshot snapshot() const;

 private:
  struct Entry {
    std::uint64_t count = 0;
    double first = 0.0;
    double last = 0.0;
  };

  std::uint32_t bitrate_;
  std::uint32_t data_bitrate_;
  std::uint64_t frames_ = 0;
  std::uint64_t bytes_ = 0;
  std::uint64_t nominal_bits_ = 0;
  std::uint64_t data_bits_ = 0;
  std::uint64_t brs_frames_ = 0;
  double first_ = 0.0;
  double last_ = 0.0;
  std::map<std::uint64_t, Entry> entries_;
};

[[nodiscard]] std::string format_report(const StatsSnapshot& stats);

}  // namespace canbus
