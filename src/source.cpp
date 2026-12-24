#include "canbus/source.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <ostream>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <thread>

namespace canbus {
namespace {

constexpr unsigned kDefaultCycleMs = 100;
constexpr double kTwoPi = 6.283185307179586;
constexpr std::chrono::milliseconds kStopPollInterval{20};

std::mt19937::result_type seed_for(double start) noexcept {
  static_assert(sizeof(start) == sizeof(std::uint64_t), "start time is mixed as 64 bits");
  std::uint64_t bits = 0x9E3779B97F4A7C15ULL;
  std::uint64_t now = 0;
  std::memcpy(&now, &start, sizeof now);
  bits ^= now + (now >> 32);
  return static_cast<std::mt19937::result_type>(bits);
}

std::vector<std::int64_t> multiplex_pages(const Message& message) {
  if (find_multiplexor(message) == nullptr) {
    return {};
  }
  std::set<std::int64_t> pages;
  for (const Signal& signal : message.signals) {
    if (signal.multiplex_value) {
      pages.insert(*signal.multiplex_value);
    }
  }
  return {pages.begin(), pages.end()};
}

}  // namespace

LogSource::LogSource(const std::vector<LogLine>& lines, bool loop) : loop_(loop) {
  frames_.reserve(lines.size());
  std::transform(lines.begin(), lines.end(), std::back_inserter(frames_),
                 [](const LogLine& line) { return line.frame; });
  if (!lines.empty()) {
    iface_ = lines.front().iface;
    span_ = std::max(0.0, frames_.back().timestamp - frames_.front().timestamp);
  }
}

ReadStatus LogSource::next(CanFrame& out) {
  if (index_ >= frames_.size()) {
    if (!loop_ || frames_.empty()) {
      return ReadStatus::End;
    }
    offset_ += span_ + 0.001;
    index_ = 0;
  }
  out = frames_[index_++];
  out.timestamp += offset_;
  return ReadStatus::Frame;
}

GeneratorSource::GeneratorSource(const Database& db, double start_time)
    : start_(start_time), rng_(seed_for(start_time)) {
  for (const Message& message : db.messages()) {
    Slot slot;
    slot.message = message;
    slot.pages = multiplex_pages(message);
    const unsigned configured = message.cycle_ms.value_or(0);
    slot.period_s = (configured > 0 ? configured : kDefaultCycleMs) / 1000.0;
    slots_.push_back(std::move(slot));
  }
  if (slots_.empty()) {
    throw std::invalid_argument("the DBC defines no messages to generate");
  }
}

double GeneratorSource::due(const Slot& slot) const noexcept {
  return start_ + static_cast<double>(slot.tick) * slot.period_s;
}

ReadStatus GeneratorSource::next(CanFrame& out) {
  const auto earliest = std::min_element(
      slots_.begin(), slots_.end(),
      [this](const Slot& a, const Slot& b) { return due(a) < due(b); });
  const auto slot_index = static_cast<std::size_t>(earliest - slots_.begin());
  const Message& message = earliest->message;
  const double when = due(*earliest);

  out = CanFrame{};
  out.id = message.id;
  out.extended = message.extended;
  out.len = static_cast<std::uint8_t>(message.dlc);
  out.fd = message.dlc > 8;
  out.brs = out.fd;
  out.timestamp = when;
  std::optional<std::int64_t> page;
  if (!earliest->pages.empty()) {
    page = earliest->pages[static_cast<std::size_t>(earliest->tick % earliest->pages.size())];
  }
  for (std::size_t i = 0; i < message.signals.size(); ++i) {
    const Signal& signal = message.signals[i];
    if (signal.multiplex_value && signal.multiplex_value != page) {
      continue;
    }
    if (signal.is_multiplexor && page) {
      const double physical = static_cast<double>(*page) * signal.factor + signal.offset;
      (void)encode_signal(signal, physical, out.data.data(), out.len);
      continue;
    }
    // Named values are a closed set. A sweep would emit raw numbers the table
    // never describes, so pick one of the listed raw values instead.
    if (!signal.value_names.empty()) {
      std::uniform_int_distribution<std::size_t> pick(std::size_t{0},
                                                     signal.value_names.size() - 1);
      const auto index = static_cast<std::ptrdiff_t>(pick(rng_));
      const auto chosen = std::next(signal.value_names.begin(), index);
      const double physical =
          static_cast<double>(chosen->first) * signal.factor + signal.offset;
      (void)encode_signal(signal, physical, out.data.data(), out.len);
      continue;
    }
    const auto [low, high] = physical_range(signal);
    const auto k = static_cast<double>(slot_index + i);
    const double wave = std::sin(kTwoPi * (when - start_) / (4.0 + k) + 0.7 * k);
    const double value = (low + high) / 2.0 + (high - low) / 2.0 * wave;
    (void)encode_signal(signal, value, out.data.data(), out.len);
  }
  ++earliest->tick;
  return ReadStatus::Frame;
}

PacedSource::PacedSource(std::unique_ptr<FrameSource> inner, double speed,
                         const std::atomic<bool>& stop)
    : inner_(std::move(inner)), speed_(speed), stop_(&stop) {
  if (!(speed > 0.0)) {
    throw std::invalid_argument("speed must be greater than zero");
  }
}

ReadStatus PacedSource::next(CanFrame& out) {
  const ReadStatus status = inner_->next(out);
  if (status != ReadStatus::Frame) {
    return status;
  }
  if (!started_) {
    started_ = true;
    first_timestamp_ = out.timestamp;
    wall_start_ = std::chrono::steady_clock::now();
    return ReadStatus::Frame;
  }
  const auto offset = std::chrono::duration<double>((out.timestamp - first_timestamp_) / speed_);
  const auto deadline = wall_start_ + std::chrono::duration_cast<std::chrono::steady_clock::duration>(offset);
  for (;;) {
    if (stop_->load()) {
      return ReadStatus::End;
    }
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) {
      return ReadStatus::Frame;
    }
    std::this_thread::sleep_for(std::min<std::chrono::steady_clock::duration>(
        deadline - now, kStopPollInterval));
  }
}

void StreamSink::send(const CanFrame& frame) {
  *out_ << format_frame(frame, iface_) << '\n' << std::flush;
}

}  // namespace canbus
