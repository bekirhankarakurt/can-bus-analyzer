#include "canbus/source.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <iterator>
#include <map>
#include <ostream>
#include <optional>
#include <random>
#include <set>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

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

const Signal* find_named(const Message& message, const std::string& name) {
  const auto it = std::find_if(message.signals.begin(), message.signals.end(),
                               [&](const Signal& signal) { return signal.name == name; });
  return it == message.signals.end() ? nullptr : &*it;
}

bool ranges_contain(const std::vector<MultiplexRange>& ranges, std::int64_t raw) {
  return std::any_of(ranges.begin(), ranges.end(),
                     [raw](const MultiplexRange& range) { return raw >= range.lo && raw <= range.hi; });
}

bool range_contains(const Signal& signal, std::int64_t raw) {
  return ranges_contain(signal.multiplex_ranges, raw);
}

bool is_simple_multiplex(const Message& message) {
  const Signal* root = find_multiplexor(message);
  if (root == nullptr) {
    return false;
  }
  unsigned multiplexors = 0;
  for (const Signal& signal : message.signals) {
    if (signal.is_multiplexor) {
      ++multiplexors;
    }
    if (signal.multiplexor.empty()) {
      continue;
    }
    if (signal.multiplexor != root->name || signal.multiplex_ranges.size() != 1 ||
        signal.multiplex_ranges.front().lo != signal.multiplex_ranges.front().hi ||
        !signal.multiplex_value ||
        signal.multiplex_ranges.front().lo != *signal.multiplex_value) {
      return false;
    }
  }
  return multiplexors == 1;
}

std::vector<std::int64_t> multiplex_pages(const Message& message) {
  if (!is_simple_multiplex(message)) {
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

void append_unique(std::vector<std::int64_t>& values, std::int64_t value) {
  if (std::find(values.begin(), values.end(), value) == values.end()) {
    values.push_back(value);
  }
}

std::vector<std::int64_t> representatives(const Signal& parent,
                                          const std::vector<MultiplexRange>& ranges) {
  std::vector<std::int64_t> named;
  for (const auto& entry : parent.value_names) {
    if (ranges_contain(ranges, entry.first)) {
      named.push_back(entry.first);
    }
  }
  if (!named.empty()) {
    return named;
  }
  std::vector<std::int64_t> values;
  for (const MultiplexRange& range : ranges) {
    append_unique(values, range.lo);
    if (range.hi != range.lo) {
      append_unique(values, range.hi);
    }
  }
  return values;
}

using MuxPlan = std::map<std::string, std::int64_t>;

void fill_chain(MuxPlan& plan, const Message& message, const Signal& signal,
                std::int64_t parent_value) {
  const Signal* current = &signal;
  std::int64_t chosen = parent_value;
  while (!current->multiplexor.empty()) {
    plan[current->multiplexor] = chosen;
    const Signal* parent = find_named(message, current->multiplexor);
    if (parent == nullptr || parent->multiplexor.empty()) {
      return;
    }
    const Signal* ancestor = find_named(message, parent->multiplexor);
    if (ancestor == nullptr) {
      return;
    }
    const std::vector<std::int64_t> options = representatives(*ancestor, parent->multiplex_ranges);
    if (options.empty()) {
      return;
    }
    chosen = options.front();
    current = parent;
  }
}

std::vector<MuxPlan> multiplex_plans(const Message& message) {
  if (find_multiplexor(message) == nullptr || is_simple_multiplex(message)) {
    return {};
  }
  std::vector<MuxPlan> plans;
  for (const Signal& signal : message.signals) {
    if (signal.multiplexor.empty()) {
      continue;
    }
    const Signal* parent = find_named(message, signal.multiplexor);
    if (parent == nullptr) {
      continue;
    }
    for (const std::int64_t value : representatives(*parent, signal.multiplex_ranges)) {
      MuxPlan plan;
      fill_chain(plan, message, signal, value);
      plans.push_back(std::move(plan));
    }
  }
  return plans;
}

bool selected_by_plan(const Message& message, const Signal& signal, const MuxPlan& plan) {
  const Signal* current = &signal;
  std::set<std::string> seen;
  while (!current->multiplexor.empty()) {
    if (!seen.insert(current->name).second) {
      return false;
    }
    const auto found = plan.find(current->multiplexor);
    if (found == plan.end() || !range_contains(*current, found->second)) {
      return false;
    }
    current = find_named(message, current->multiplexor);
    if (current == nullptr) {
      return false;
    }
  }
  return true;
}

void encode_raw(const Signal& signal, std::int64_t raw, CanFrame& frame) {
  const double physical = static_cast<double>(raw) * signal.factor + signal.offset;
  (void)encode_signal(signal, physical, frame.data.data(), frame.len);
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
    slot.mux_plans = multiplex_plans(message);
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
  const MuxPlan* plan = nullptr;
  if (!earliest->pages.empty()) {
    page = earliest->pages[static_cast<std::size_t>(earliest->tick % earliest->pages.size())];
  } else if (!earliest->mux_plans.empty()) {
    plan = &earliest->mux_plans[static_cast<std::size_t>(earliest->tick % earliest->mux_plans.size())];
  }
  for (std::size_t i = 0; i < message.signals.size(); ++i) {
    const Signal& signal = message.signals[i];
    if (page && signal.multiplex_value && signal.multiplex_value != page) {
      continue;
    }
    if (plan != nullptr && !selected_by_plan(message, signal, *plan)) {
      continue;
    }
    if (signal.is_multiplexor && page) {
      encode_raw(signal, *page, out);
      continue;
    }
    if (plan != nullptr && signal.is_multiplexor) {
      const auto found = plan->find(signal.name);
      if (found != plan->end()) {
        encode_raw(signal, found->second, out);
        continue;
      }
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
