#include <algorithm>

#include "canbus/candump.hpp"
#include "canbus/dbc.hpp"
#include "canbus/live.hpp"
#include "canbus/stats.hpp"
#include "test_framework.hpp"

using namespace canbus;

namespace {

CanFrame frame(std::uint32_t id, std::uint8_t len, double t) {
  CanFrame f;
  f.id = id;
  f.len = len;
  f.timestamp = t;
  return f;
}

CanFrame filled(std::uint32_t id, std::uint8_t len, std::uint8_t byte) {
  CanFrame f = frame(id, len, 0);
  std::fill_n(f.data.begin(), len, byte);
  return f;
}

CanFrame fd_filled(std::uint32_t id, std::uint8_t len, std::uint8_t byte, bool brs) {
  CanFrame f = filled(id, len, byte);
  f.fd = true;
  f.brs = brs;
  return f;
}

void check_bits(const CanFrame& f, std::size_t nominal, std::size_t data) {
  const WireBits bits = wire_bits(f);
  CHECK_EQ(bits.nominal, nominal);
  CHECK_EQ(bits.data, data);
}

}  // namespace

// Expected lengths come from a separate bit-string model of the frame format, not from
// this implementation. Unstuffed classical frames take 47 (standard) or 67 (extended) bits
// plus the payload.
TEST(stats, classical_wire_bits_include_stuff_bits) {
  check_bits(frame(0, 0, 0), 47 + 6, 0);  // 34 dominant bits including the CRC
  check_bits(frame(1, 0, 0), 50, 0);
  check_bits(frame(1, 8, 0), 128, 0);
  check_bits(filled(0x555, 8, 0xAA), 112, 0);  // alternating bits: only the CRC needs stuffing
  check_bits(filled(0x7FF, 8, 0xFF), 126, 0);
  check_bits(filled(0x078, 8, 0x3C), 131, 0);  // stuff bits extend the following runs
  CanFrame ext = frame(1, 8, 0);
  ext.extended = true;
  check_bits(ext, 149, 0);
}

TEST(stats, remote_frames_have_no_payload_bits) {
  CanFrame rtr = filled(1, 4, 0xFF);
  rtr.rtr = true;
  check_bits(rtr, 50, 0);
}

TEST(stats, fd_wire_bits_split_at_the_bit_rate_switch) {
  check_bits(fd_filled(1, 64, 0, false), 683, 0);
  check_bits(fd_filled(1, 64, 0, true), 31, 652);
  check_bits(fd_filled(0x555, 0, 0, false), 63, 0);
  check_bits(fd_filled(0x555, 0, 0, true), 29, 33);
  CanFrame ext = fd_filled(0x15555555, 8, 0x55, true);
  ext.extended = true;
  check_bits(ext, 48, 97);
}

TEST(stats, fd_crc_field_grows_above_16_bytes) {
  check_bits(fd_filled(0x555, 16, 0x55, true), 29, 161);
  check_bits(fd_filled(0x555, 20, 0x55, true), 29, 198);  // 32 payload + 5 CRC field bits more
}

TEST(stats, fd_payload_ending_in_five_equal_bits_gets_no_extra_stuff_bit) {
  check_bits(fd_filled(0x555, 1, 0x1F, true), 29, 41);  // the fixed stuff bit replaces it
}

TEST(stats, wire_bits_tolerate_out_of_range_lengths) {
  CanFrame classical = frame(1, 200, 0);
  check_bits(classical, 128, 0);
  classical.fd = true;
  check_bits(classical, 683, 0);
}

TEST(stats, load_rate_and_period) {
  StatsCollector stats(500000);
  stats.add(frame(0x100, 8, 10.0));
  stats.add(frame(0x100, 8, 10.5));
  stats.add(frame(0x200, 8, 11.0));
  const StatsSnapshot s = stats.snapshot();
  CHECK_EQ(s.frames, std::uint64_t{3});
  CHECK_EQ(s.bytes, std::uint64_t{24});
  CHECK_NEAR(s.duration_s, 1.0, 1e-12);
  CHECK_NEAR(s.frames_per_s, 3.0, 1e-12);
  CHECK_NEAR(s.load_percent, 100.0 * 3 * 126.0 / 500000.0, 1e-9);
  CHECK_EQ(s.ids.size(), std::size_t{2});
  CHECK_EQ(s.ids[0].id, 0x100u);
  CHECK_EQ(s.ids[0].count, std::uint64_t{2});
  CHECK_NEAR(s.ids[0].period_ms, 500.0, 1e-9);
  CHECK_NEAR(s.ids[1].period_ms, 0.0, 0.0);
}

TEST(stats, data_phase_is_costed_at_the_data_bitrate) {
  const auto load = [](StatsCollector stats) {
    CanFrame f = fd_filled(1, 64, 0, true);
    stats.add(f);
    f.timestamp = 1.0;
    stats.add(f);
    return stats.snapshot().load_percent;
  };
  CHECK_NEAR(load(StatsCollector(500000)), 100.0 * 2 * 683.0 / 500000.0, 1e-9);
  CHECK_NEAR(load(StatsCollector(500000, 2000000)),
             100.0 * 2 * (31.0 / 500000.0 + 652.0 / 2000000.0), 1e-9);
}

TEST(stats, report_names_the_data_bitrate_only_with_switched_frames) {
  StatsCollector stats(500000, 2000000);
  stats.add(frame(1, 8, 0));
  stats.add(fd_filled(1, 8, 0, false));
  CHECK(format_report(stats.snapshot()).find("data phase") == std::string::npos);
  stats.add(fd_filled(1, 8, 0, true));
  CHECK(format_report(stats.snapshot()).find("500000 bit/s, CAN FD data phase at 2000000 bit/s\n") !=
        std::string::npos);
}

TEST(stats, empty_and_single_frame_have_zero_rates) {
  StatsCollector stats(250000);
  CHECK_EQ(stats.snapshot().frames, std::uint64_t{0});
  stats.add(frame(1, 1, 5.0));
  CHECK_NEAR(stats.snapshot().load_percent, 0.0, 0.0);
  CHECK_THROWS(StatsCollector(0));
  CHECK_THROWS(StatsCollector(0, 0));
  CHECK_THROWS(StatsCollector(500000, 499999));
}

TEST(stats, report_lists_every_id) {
  StatsCollector stats(500000);
  stats.add(frame(0x100, 8, 0.0));
  stats.add(frame(0x18FEF100, 1, 1.0));
  CanFrame ext = frame(0x18FEF100, 1, 1.0);
  ext.extended = true;
  stats.add(ext);
  const std::string report = format_report(stats.snapshot());
  CHECK(report.find("Bus load") != std::string::npos);
  CHECK(report.find("100 ") != std::string::npos);
  CHECK(report.find("18FEF100") != std::string::npos);
}

TEST(live, renders_latest_values_with_decoded_signals) {
  const Database db = Database::load(std::string(CANBUS_FIXTURE_DIR) + "/sample.dbc");
  LiveView view(&db);
  for (const LogLine& line : read_log_file(std::string(CANBUS_FIXTURE_DIR) + "/sample.log")) {
    view.update(line.frame);
  }
  const std::string text = view.render(StatsSnapshot{});
  CHECK(text.find("EngineData") != std::string::npos);
  CHECK(text.find("EngineSpeed=3000 rpm") != std::string::npos);  // latest, not first, frame
  CHECK(text.find("Gear=0 (Park)") != std::string::npos);
  CHECK(text.find("EngineSpeed=1500 rpm") == std::string::npos);
  CHECK(text.find("SteeringAngle=-12.3 deg") != std::string::npos);
  CHECK(text.find("7FF") != std::string::npos);
}

TEST(live, works_without_a_database) {
  LiveView view(nullptr);
  view.update(frame(0x123, 2, 0));
  CHECK(view.render(StatsSnapshot{}).find("123") != std::string::npos);
}

TEST(live, nested_multiplex_pages_keep_their_last_values) {
  const Database db = Database::load(std::string(CANBUS_FIXTURE_DIR) + "/extended_mux.dbc");
  LiveView view(&db);
  view.update(parse_line("(1.0) vcan0 500#00012A0700000000")->frame);
  view.update(parse_line("(1.1) vcan0 500#01012A0800000000")->frame);
  const std::string text = view.render(StatsSnapshot{});
  CHECK(text.find("Root=1") != std::string::npos);
  CHECK(text.find("Plain=8") != std::string::npos);
  CHECK(text.find("Branch=1") != std::string::npos);
  CHECK(text.find("Leaf=42") != std::string::npos);
}
