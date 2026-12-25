#include <atomic>
#include <chrono>
#include <set>
#include <sstream>
#include <string>

#include "canbus/dbc.hpp"
#include "canbus/socketcan.hpp"
#include "canbus/source.hpp"
#include "test_framework.hpp"

using namespace canbus;

namespace {

std::vector<LogLine> fixture_log() {
  return read_log_file(std::string(CANBUS_FIXTURE_DIR) + "/sample.log");
}

Database fixture_dbc() { return Database::load(std::string(CANBUS_FIXTURE_DIR) + "/sample.dbc"); }

}  // namespace

TEST(sources, log_source_replays_in_order_then_ends) {
  LogSource source(fixture_log());
  CHECK_EQ(source.name(), std::string("vcan0"));
  CanFrame f;
  int count = 0;
  double last = 0.0;
  while (source.next(f) == ReadStatus::Frame) {
    CHECK(f.timestamp >= last);
    last = f.timestamp;
    ++count;
  }
  CHECK_EQ(count, 6);
  CHECK(source.next(f) == ReadStatus::End);
}

TEST(sources, log_source_loop_keeps_timestamps_increasing) {
  LogSource source(fixture_log(), true);
  CanFrame f;
  double last = 0.0;
  for (int i = 0; i < 20; ++i) {
    CHECK(source.next(f) == ReadStatus::Frame);
    CHECK(f.timestamp > last);
    last = f.timestamp;
  }
}

TEST(sources, empty_log_source_ends_even_when_looping) {
  LogSource source({}, true);
  CanFrame f;
  CHECK(source.next(f) == ReadStatus::End);
}

TEST(sources, generator_honours_cycle_times_and_signal_ranges) {
  const Database db = fixture_dbc();
  GeneratorSource gen(db, 1000.0);
  CanFrame f;
  double previous_engine = -1.0;
  int engine_frames = 0;
  for (int i = 0; i < 400; ++i) {
    CHECK(gen.next(f) == ReadStatus::Frame);
    const Message* message = db.find(f.id, f.extended);
    CHECK(message != nullptr);
    if (message == nullptr) {
      return;
    }
    for (const DecodedSignal& d : decode_message(*message, f)) {
      const auto [lo, hi] = physical_range(*d.signal);
      CHECK(d.value >= lo - d.signal->factor && d.value <= hi + d.signal->factor);
    }
    if (f.id == 256) {
      if (previous_engine >= 0.0) {
        CHECK_NEAR(f.timestamp - previous_engine, 0.010, 1e-9);
      }
      previous_engine = f.timestamp;
      ++engine_frames;
    }
  }
  CHECK(engine_frames > 100);
}

TEST(sources, generator_emits_fd_frames_for_long_messages_and_is_deterministic) {
  const Database db = fixture_dbc();
  GeneratorSource a(db, 5.0);
  GeneratorSource b(db, 5.0);
  bool saw_fd = false;
  for (int i = 0; i < 200; ++i) {
    CanFrame fa;
    CanFrame fb;
    CHECK(a.next(fa) == ReadStatus::Frame && b.next(fb) == ReadStatus::Frame);
    CHECK(same_content(fa, fb));
    if (fa.id == 768) {
      saw_fd = true;
      CHECK(fa.fd && fa.brs && fa.len == 12);
    }
  }
  CHECK(saw_fd);
}

TEST(sources, generator_draws_named_values_only) {
  std::istringstream in(
      "BO_ 10 Only: 2 N\n"
      " SG_ State : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Free : 8|8@1+ (1,0) [0|255] \"\" N\n"
      "VAL_ 10 State 1 \"A\" 4 \"B\" 9 \"C\" ;\n");
  const Database db = Database::parse(in);
  GeneratorSource left(db, 42.0);
  GeneratorSource right(db, 42.0);
  bool saw1 = false;
  bool saw4 = false;
  bool saw9 = false;
  bool free_outside = false;
  for (int i = 0; i < 100; ++i) {
    CanFrame a;
    CanFrame b;
    CHECK(left.next(a) == ReadStatus::Frame);
    CHECK(right.next(b) == ReadStatus::Frame);
    CHECK(same_content(a, b));
    const auto decoded = decode_message(*db.find(10, false), a);
    CHECK_EQ(decoded.size(), std::size_t{2});
    if (decoded.size() != 2) {
      return;
    }
    const DecodedSignal* state = nullptr;
    const DecodedSignal* sweep = nullptr;
    for (const DecodedSignal& d : decoded) {
      if (d.signal->name == "State") {
        state = &d;
      } else if (d.signal->name == "Free") {
        sweep = &d;
      }
    }
    CHECK(state != nullptr && state->raw.has_value());
    CHECK(sweep != nullptr && sweep->raw.has_value());
    if (state == nullptr || !state->raw.has_value() || sweep == nullptr || !sweep->raw.has_value()) {
      return;
    }
    const std::int64_t raw = *state->raw;
    CHECK(raw == 1 || raw == 4 || raw == 9);
    saw1 = saw1 || raw == 1;
    saw4 = saw4 || raw == 4;
    saw9 = saw9 || raw == 9;
    if (*sweep->raw != 1 && *sweep->raw != 4 && *sweep->raw != 9) {
      free_outside = true;
    }
  }
  CHECK(saw1);
  CHECK(saw4);
  CHECK(saw9);
  CHECK(free_outside);
}

TEST(sources, generator_cycles_through_multiplexor_values) {
  // Every signal is a single named value, so the expected bytes follow by hand:
  // page 2 carries 0xAA in byte 1, page 5 carries 0xBB in byte 2, 0xCC is always sent.
  std::istringstream in(
      "BO_ 10 Paged: 4 N\n"
      " SG_ Five m5 : 16|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Two m2 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Mux M : 0|8@1+ (2,1) [0|0] \"\" N\n"
      " SG_ Always : 24|8@1+ (1,0) [0|255] \"\" N\n"
      "VAL_ 10 Five 187 \"BB\" ;\n"
      "VAL_ 10 Two 170 \"AA\" ;\n"
      "VAL_ 10 Always 204 \"CC\" ;\n"
      "VAL_ 10 Mux 2 \"Two\" 5 \"Five\" 9 \"Unused\" ;\n");
  GeneratorSource gen(Database::parse(in), 0.0);
  for (const char* expected : {"02AA00CC", "0500BBCC", "02AA00CC", "0500BBCC"}) {
    CanFrame f;
    CHECK(gen.next(f) == ReadStatus::Frame);
    const std::string line = format_frame(f, "gen0");
    CHECK_EQ(line.substr(line.find('#') + 1), std::string(expected));
  }
}

TEST(sources, generator_covers_every_nested_multiplexed_signal) {
  const Database db = Database::load(std::string(CANBUS_FIXTURE_DIR) + "/extended_mux.dbc");
  GeneratorSource gen(db, 0.0);
  std::set<std::string> seen;
  for (int i = 0; i < 16; ++i) {
    CanFrame frame;
    CHECK(gen.next(frame) == ReadStatus::Frame);
    const Message* message = db.find(frame.id, frame.extended);
    CHECK(message != nullptr);
    if (message == nullptr) {
      return;
    }
    const auto decoded = decode_message(*message, frame);
    std::set<std::string> present;
    for (const DecodedSignal& item : decoded) {
      present.insert(item.signal->name);
      seen.insert(item.signal->name);
      const Signal* current = item.signal;
      while (!current->multiplexor.empty()) {
        CHECK(present.count(current->multiplexor) != 0);
        const DecodedSignal* parent = nullptr;
        for (const DecodedSignal& candidate : decoded) {
          if (candidate.signal->name == current->multiplexor) {
            parent = &candidate;
          }
        }
        CHECK(parent != nullptr && parent->raw.has_value());
        if (parent == nullptr || !parent->raw.has_value()) {
          return;
        }
        bool in_range = false;
        for (const MultiplexRange& range : current->multiplex_ranges) {
          in_range = in_range || (*parent->raw >= range.lo && *parent->raw <= range.hi);
        }
        CHECK(in_range);
        current = parent->signal;
      }
    }
    CHECK(present.count("Root") != 0);
    CHECK(present.count("Plain") != 0);
  }
  CHECK(seen.count("Branch") != 0);
  CHECK(seen.count("Leaf") != 0);
}

TEST(sources, generator_leaves_inactive_overlapping_signals_unwritten) {
  std::istringstream in(
      "BO_ 10 Pages: 2 N\n"
      " SG_ Mux M : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Low m0 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ High m1 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      "VAL_ 10 Low 17 \"Low\" ;\n"
      "VAL_ 10 High 34 \"High\" ;\n");
  GeneratorSource gen(Database::parse(in), 0.0);
  CanFrame first;
  CanFrame second;
  CHECK(gen.next(first) == ReadStatus::Frame);
  CHECK(gen.next(second) == ReadStatus::Frame);
  CHECK_EQ(static_cast<int>(first.data[0]), 0);
  CHECK_EQ(static_cast<int>(first.data[1]), 17);
  CHECK_EQ(static_cast<int>(second.data[0]), 1);
  CHECK_EQ(static_cast<int>(second.data[1]), 34);
}

TEST(sources, generator_prefers_named_multiplexor_values_inside_ranges) {
  std::istringstream in(
      "BO_ 1 A: 2 N\n"
      " SG_ Mux M : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Wide m0 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      "SG_MUL_VAL_ 1 Wide Mux 0-5;\n"
      "VAL_ 1 Mux 2 \"Two\" 9 \"Nine\" ;\n"
      "VAL_ 1 Wide 7 \"Seven\" ;\n");
  const Database db = Database::parse(in);
  GeneratorSource gen(db, 0.0);
  bool saw_two = false;
  for (int i = 0; i < 4; ++i) {
    CanFrame frame;
    CHECK(gen.next(frame) == ReadStatus::Frame);
    const auto decoded = decode_message(*db.find(1, false), frame);
    CHECK(decoded.size() >= 1);
    if (decoded.empty() || !decoded[0].raw.has_value()) {
      return;
    }
    CHECK_EQ(*decoded[0].raw, std::int64_t{2});
    saw_two = true;
    bool saw_wide = false;
    for (const DecodedSignal& item : decoded) {
      if (item.signal->name == "Wide") {
        saw_wide = true;
        CHECK_EQ(format_signal(item), std::string("Wide=7 (Seven)"));
      }
    }
    CHECK(saw_wide);
  }
  CHECK(saw_two);
}

TEST(sources, generator_rejects_empty_database) {
  std::istringstream empty("VERSION \"\"\n");
  CHECK_THROWS(GeneratorSource(Database::parse(empty), 0.0));
}

TEST(sources, paced_source_waits_for_frame_timestamps) {
  std::atomic<bool> stop{false};
  PacedSource paced(std::make_unique<LogSource>(fixture_log()), 1.0, stop);
  CanFrame f;
  const auto start = std::chrono::steady_clock::now();
  int count = 0;
  while (paced.next(f) == ReadStatus::Frame) {
    ++count;
  }
  const auto elapsed = std::chrono::steady_clock::now() - start;
  CHECK_EQ(count, 6);
  CHECK(elapsed >= std::chrono::milliseconds(28));  // log spans 30 ms
  CHECK(elapsed < std::chrono::milliseconds(500));
}

TEST(sources, paced_source_stops_promptly_when_requested) {
  std::atomic<bool> stop{false};
  PacedSource paced(std::make_unique<LogSource>(fixture_log()), 0.00001, stop);  // ~50 min span
  CanFrame f;
  CHECK(paced.next(f) == ReadStatus::Frame);
  stop.store(true);
  CHECK(paced.next(f) == ReadStatus::End);
  CHECK_THROWS(PacedSource(std::make_unique<LogSource>(fixture_log()), 0.0, stop));
}

TEST(sources, stream_sink_prints_candump_lines) {
  std::ostringstream out;
  StreamSink sink(out, "gen0");
  sink.send(fixture_log()[0].frame);
  CHECK_EQ(out.str(), std::string("(1700000000.000000) gen0 100#7017826400000000\n"));
}

TEST(sources, socketcan_reports_missing_interface) {
  CHECK_THROWS(SocketCan("nonexistent0"));
  CHECK_THROWS(SocketCan(""));
  CHECK_THROWS(SocketCan("interface_name_too_long"));
}
