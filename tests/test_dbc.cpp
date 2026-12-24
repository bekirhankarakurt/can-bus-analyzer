#include <cmath>
#include <sstream>
#include <string_view>

#include "canbus/candump.hpp"
#include "canbus/dbc.hpp"
#include "test_framework.hpp"

using namespace canbus;

namespace {

Database fixture() { return Database::load(std::string(CANBUS_FIXTURE_DIR) + "/sample.dbc"); }

const Signal& signal_of(const Message& m, std::string_view name) {
  for (const Signal& s : m.signals) {
    if (s.name == name) {
      return s;
    }
  }
  throw std::runtime_error("no such signal");
}

}  // namespace

TEST(dbc, parses_messages_signals_and_cycle_times) {
  const Database db = fixture();
  CHECK_EQ(db.messages().size(), std::size_t{5});
  const Message* engine = db.find(256, false);
  CHECK(engine != nullptr);
  if (engine == nullptr) {
    return;
  }
  CHECK_EQ(engine->name, std::string("EngineData"));
  CHECK_EQ(engine->signals.size(), std::size_t{4});
  CHECK(engine->cycle_ms.has_value() && *engine->cycle_ms == 10u);
  const Signal& gear = signal_of(*engine, "Gear");
  CHECK_EQ(gear.value_names.size(), std::size_t{5});
  CHECK_EQ(gear.value_names.at(3), std::string("Drive"));
  CHECK_EQ(gear.value_names.at(0), std::string("Park"));
  const char* park = value_name(gear, 0);
  CHECK(park != nullptr);
  if (park != nullptr) {
    CHECK_EQ(std::string(park), std::string("Park"));
  }
  const Signal& temp = signal_of(*engine, "CoolantTemp");
  CHECK_NEAR(temp.offset, -40.0, 0.0);
  CHECK_EQ(temp.unit, std::string("degC"));
  CHECK(signal_of(*db.find(512, false), "SteeringAngle").byte_order == ByteOrder::BigEndian);
  CHECK(signal_of(*db.find(512, false), "SteeringAngle").sign == Sign::Signed);
}

TEST(dbc, extended_ids_are_distinct_from_standard) {
  const Database db = fixture();
  const Message* cruise = db.find(0x18FEF100, true);
  CHECK(cruise != nullptr);
  CHECK(db.find(0x18FEF100, false) == nullptr);
  CHECK(db.find(0x100, true) == nullptr);
}

TEST(dbc, parses_multiplexor_and_multiplexed_markers) {
  const Database db = fixture();
  CHECK_EQ(db.skipped_multiplexed(), std::size_t{0});
  const Message& diagnostics = *db.find(1024, false);
  CHECK_EQ(diagnostics.signals.size(), std::size_t{3});
  CHECK(find_multiplexor(diagnostics) == &signal_of(diagnostics, "Page"));
  CHECK(!signal_of(diagnostics, "Page").multiplex_value.has_value());
  CHECK(signal_of(diagnostics, "PageData").multiplex_value == std::int64_t{0});
  CHECK(signal_of(diagnostics, "PageTemp").multiplex_value == std::int64_t{1});
  CHECK(!signal_of(diagnostics, "PageTemp").is_multiplexor);
  CHECK(find_multiplexor(*db.find(256, false)) == nullptr);
}

TEST(dbc, decodes_only_the_selected_multiplexed_signals) {
  const Database db = fixture();
  const Message& diagnostics = *db.find(1024, false);
  const auto decode = [&](const std::string& data) {
    return decode_message(diagnostics, parse_line("(1.0) vcan0 400#" + data)->frame);
  };
  // Page 0: bytes 34 12 are the little-endian word 0x1234 = 4660.
  const auto page0 = decode("0034120000000000");
  CHECK_EQ(page0.size(), std::size_t{2});
  if (page0.size() == 2) {
    CHECK_EQ(format_signal(page0[0]), std::string("Page=0"));
    CHECK_EQ(format_signal(page0[1]), std::string("PageData=4660"));
  }
  // Page 1: byte F6 is -10 as int8, times 0.5.
  const auto page1 = decode("01F6120000000000");
  CHECK_EQ(page1.size(), std::size_t{2});
  if (page1.size() == 2) {
    CHECK_EQ(format_signal(page1[0]), std::string("Page=1"));
    CHECK_EQ(format_signal(page1[1]), std::string("PageTemp=-5 degC"));
  }
  // Page 2 is not defined, so only the multiplexor itself is known.
  const auto page2 = decode("0234120000000000");
  CHECK_EQ(page2.size(), std::size_t{1});
  // Page 0 selected, but the frame ends before PageData does.
  CHECK_EQ(decode("0034").size(), std::size_t{1});
}

TEST(dbc, multiplexor_may_follow_its_signals_and_use_scaling) {
  // Big-endian 4-bit multiplexor in the high nibble of byte 1. Selection uses the
  // raw value 3, not the physical value 3 * 2 + 1 = 7.
  std::istringstream in(
      "BO_ 1 A: 2 N\n"
      " SG_ Three m3 : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Seven m7 : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Always : 8|4@1+ (1,0) [0|15] \"\" N\n"
      " SG_ Mux M : 15|4@0+ (2,1) [1|31] \"\" N\n");
  const Database db = Database::parse(in);
  const auto decoded = decode_message(*db.find(1, false), parse_line("(1.0) vcan0 001#2A35")->frame);
  CHECK_EQ(decoded.size(), std::size_t{3});
  if (decoded.size() == 3) {
    CHECK_EQ(format_signal(decoded[0]), std::string("Three=42"));
    CHECK_EQ(format_signal(decoded[1]), std::string("Always=5"));
    CHECK_EQ(format_signal(decoded[2]), std::string("Mux=7"));
  }
  // One byte: the multiplexor is missing, so nothing can be selected.
  CHECK(decode_message(*db.find(1, false), parse_line("(1.0) vcan0 001#2A")->frame).empty());
}

TEST(dbc, rejects_invalid_multiplexing) {
  const auto error_of = [](const std::string& signals) {
    std::istringstream in("BO_ 1 A: 8 N\n" + signals + "BO_ 2 B: 8 N\n");
    try {
      (void)Database::parse(in);
    } catch (const std::runtime_error& e) {
      return std::string(e.what());
    }
    return std::string();
  };
  const std::string tail = " : 0|8@1+ (1,0) [0|255] \"\" N\n";
  CHECK_EQ(error_of(" SG_ X" + tail + " SG_ Y m0" + tail),
           std::string("DBC line 3: multiplexed signal 'Y' in message 'A' has no multiplexor"));
  CHECK_EQ(error_of(" SG_ Y m0M" + tail),
           std::string("DBC line 2: multiplexed signal 'Y' in message 'A' has no multiplexor"));
  CHECK_EQ(error_of(" SG_ X M" + tail + " SG_ Y M" + tail),
           std::string("DBC line 3: signal 'Y' is a second multiplexor in message 'A'"));
  CHECK_EQ(error_of(" SG_ X M" + tail + " SG_ Y m256" + tail),
           std::string("DBC line 3: multiplexor 'X' cannot hold value 256 of signal 'Y'"));
  CHECK_EQ(error_of(" SG_ X M" + tail + " SG_ Y m255" + tail), std::string());
  CHECK_EQ(error_of(" SG_ X M : 0|8@1- (1,0) [0|0] \"\" N\n SG_ Y m128" + tail),
           std::string("DBC line 3: multiplexor 'X' cannot hold value 128 of signal 'Y'"));
  CHECK(!error_of(" SG_ X M" + tail + " SG_ Y m99999999999999999999" + tail).empty());
  CHECK(!error_of(" SG_ X m" + tail).empty());
  CHECK(!error_of("SG_MUL_VAL_ 1 Y X ;\n").empty());
}

TEST(dbc, skips_extended_multiplexing_but_keeps_other_signals) {
  const Database nested = Database::load(std::string(CANBUS_FIXTURE_DIR) + "/extended_mux.dbc");
  CHECK_EQ(nested.skipped_multiplexed(), std::size_t{2});
  const Message& message = *nested.find(1280, false);
  CHECK_EQ(message.signals.size(), std::size_t{2});
  CHECK_EQ(signal_of(message, "Root").name, std::string("Root"));
  CHECK_EQ(signal_of(message, "Plain").name, std::string("Plain"));

  // SG_MUL_VAL_ alone marks its message as extended; other messages are unaffected.
  std::istringstream in(
      "BO_ 1 A: 8 N\n"
      " SG_ X M : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Y m0 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      "BO_ 2 B: 8 N\n"
      " SG_ X M : 0|8@1+ (1,0) [0|255] \"\" N\n"
      " SG_ Y m0 : 8|8@1+ (1,0) [0|255] \"\" N\n"
      "SG_MUL_VAL_ 1 Y X 0-3, 5-5;\n"
      "SG_MUL_VAL_ 99 Y X 0-3;\n");
  const Database ranges = Database::parse(in);
  CHECK_EQ(ranges.skipped_multiplexed(), std::size_t{1});
  CHECK_EQ(ranges.find(1, false)->signals.size(), std::size_t{1});
  CHECK_EQ(ranges.find(2, false)->signals.size(), std::size_t{2});
}

TEST(dbc, decodes_little_endian_with_scale_and_offset) {
  const Database db = fixture();
  const auto frame = parse_line("(1.0) vcan0 100#7017826400000000")->frame;
  const auto decoded = decode_message(*db.find(256, false), frame);
  CHECK_EQ(decoded.size(), std::size_t{4});
  CHECK_NEAR(decoded[0].value, 1500.0, 1e-9);
  CHECK_NEAR(decoded[1].value, 90.0, 1e-9);
  CHECK_NEAR(decoded[2].value, 40.0, 1e-9);
  CHECK_EQ(format_signal(decoded[0]), std::string("EngineSpeed=1500 rpm"));
  CHECK(decoded[3].raw.has_value() && *decoded[3].raw == std::int64_t{0});
  CHECK_EQ(format_signal(decoded[3]), std::string("Gear=0 (Park)"));
}

TEST(dbc, decodes_big_endian_signed_and_unsigned) {
  const Database db = fixture();
  const auto frame = parse_line("(1.0) vcan0 200#FF85303901000000")->frame;
  const auto decoded = decode_message(*db.find(512, false), frame);
  CHECK_EQ(decoded.size(), std::size_t{3});
  CHECK_NEAR(decoded[0].value, -12.3, 1e-9);
  CHECK_NEAR(decoded[1].value, 123.45, 1e-9);
  CHECK_NEAR(decoded[2].value, 1.0, 0.0);
}

TEST(dbc, decodes_can_fd_payload_beyond_eight_bytes) {
  const Database db = fixture();
  const auto fd = read_log_file(std::string(CANBUS_FIXTURE_DIR) + "/sample.log")[4].frame;
  const auto decoded = decode_message(*db.find(768, false), fd);
  CHECK_EQ(decoded.size(), std::size_t{2});
  CHECK_NEAR(decoded[0].value, 1.0, 0.0);
  CHECK_NEAR(decoded[1].value, -12.0, 1e-9);
}

TEST(dbc, signals_that_do_not_fit_the_frame_are_omitted) {
  const Database db = fixture();
  CanFrame frame;
  frame.len = 2;
  CHECK_EQ(decode_message(*db.find(256, false), frame).size(), std::size_t{1});
}

TEST(dbc, encode_decode_roundtrip_for_both_byte_orders) {
  const Database db = fixture();
  for (const unsigned id : {256u, 512u}) {
    for (const Signal& s : db.find(id, false)->signals) {
      const auto [lo, hi] = physical_range(s);
      for (const double target : {lo, (lo + hi) / 2, hi}) {
        std::uint8_t data[8] = {};
        CHECK(encode_signal(s, target, data, 8));
        const auto back = decode_signal(s, data, 8);
        CHECK(back.has_value());
        if (back) {
          CHECK_NEAR(*back, target, std::abs(s.factor) / 2 + 1e-9);
        }
      }
    }
  }
}

TEST(dbc, encode_clamps_and_preserves_neighbouring_bits) {
  const Database db = fixture();
  const Signal& rpm = signal_of(*db.find(256, false), "EngineSpeed");
  std::uint8_t data[8] = {0, 0, 0xAA, 0xBB, 0, 0, 0, 0};
  CHECK(encode_signal(rpm, 1e9, data, 8));
  CHECK_EQ(static_cast<int>(data[0]), 0xFF);
  CHECK_EQ(static_cast<int>(data[1]), 0xFF);
  CHECK_EQ(static_cast<int>(data[2]), 0xAA);
  CHECK(encode_signal(rpm, -5.0, data, 8));
  CHECK_EQ(static_cast<int>(data[0]), 0);
  CHECK_EQ(static_cast<int>(data[3]), 0xBB);
  CHECK(!encode_signal(rpm, 1.0, data, 1));
}

TEST(dbc, rejects_malformed_input_with_line_numbers) {
  const auto parse = [](const std::string& text) {
    std::istringstream in(text);
    return Database::parse(in);
  };
  CHECK_THROWS(parse("SG_ X : 0|8@1+ (1,0) [0|1] \"\" N\n"));
  CHECK_THROWS(parse("BO_ 1 A: 8 N\n SG_ X : 0|8@1+ (0,0) [0|1] \"\" N\n"));
  CHECK_THROWS(parse("BO_ 1 A: 1 N\n SG_ X : 0|16@1+ (1,0) [0|1] \"\" N\n"));
  CHECK_THROWS(parse("BO_ 1 A: 8 N\nBO_ 1 B: 8 N\n"));
  CHECK_THROWS(parse("BO_ 1 A: 9 N\n"));
  CHECK_THROWS(parse("BO_ garbage\n"));
  CHECK_THROWS(Database::load("/nonexistent.dbc"));
  try {
    (void)parse("BO_ 1 A: 8 N\nBO_ nonsense\n");
    CHECK(false);
  } catch (const std::runtime_error& e) {
    CHECK(std::string(e.what()).find("line 2") != std::string::npos);
  }
}

TEST(dbc, parses_single_and_multiline_value_tables) {
  std::istringstream in(R"dbc(
BO_ 10 GearBox: 8 ECU
 SG_ Gear : 0|8@1+ (1,0) [0|7] "" ECU
 SG_ Mode : 8|8@1- (1,0) [-128|127] "" ECU
VAL_ 10 Gear 0 "Park" 3 "Drive mode" 5 "a;b" ;
VAL_ 10 Mode
 -1 "semi;colon"
 2 "say \"hi\"" ;
VAL_ 99 Gear 1 "Missing message" ;
VAL_ 10 Unknown 1 "Missing signal" ;
VAL_TABLE_ Other 0 "Nope" 1 "Still no" ;
VAL_TABLE_ Wrapped
BO_ 11 Ghost: 8 ECU
 SG_ G : 0|8@1+ (1,0) [0|1] "" ECU
;
BO_ 2147483658 Ext: 8 ECU
 SG_ Flag : 0|8@1+ (1,0) [0|1] "" ECU
VAL_ 2147483658 Flag 1 "Yes" ;
)dbc");
  const Database db = Database::parse(in);
  CHECK_EQ(db.messages().size(), std::size_t{2});
  CHECK(db.find(11, false) == nullptr);
  const Message* box = db.find(10, false);
  CHECK(box != nullptr);
  if (box == nullptr) {
    return;
  }
  CHECK_EQ(box->signals.size(), std::size_t{2});
  const Signal& gear = signal_of(*box, "Gear");
  CHECK_EQ(gear.value_names.size(), std::size_t{3});
  CHECK_EQ(gear.value_names.at(0), std::string("Park"));
  CHECK_EQ(gear.value_names.at(3), std::string("Drive mode"));
  CHECK_EQ(gear.value_names.at(5), std::string("a;b"));
  const Signal& mode = signal_of(*box, "Mode");
  CHECK_EQ(mode.value_names.at(std::int64_t{-1}), std::string("semi;colon"));
  CHECK_EQ(mode.value_names.at(2), std::string("say \"hi\""));
  const Message* ext = db.find(10, true);
  CHECK(ext != nullptr);
  if (ext != nullptr) {
    CHECK_EQ(signal_of(*ext, "Flag").value_names.at(1), std::string("Yes"));
  }
}

TEST(dbc, malformed_val_reports_line_number) {
  const auto parse = [](const std::string& text) {
    std::istringstream in(text);
    return Database::parse(in);
  };
  try {
    (void)parse("BO_ 1 A: 8 N\n SG_ X : 0|8@1+ (1,0) [0|1] \"\" N\n VAL_ 1 X nope ;\n");
    CHECK(false);
  } catch (const std::runtime_error& e) {
    CHECK(std::string(e.what()).find("line 3") != std::string::npos);
  }
  CHECK_THROWS(parse("VAL_ ;\n"));
  CHECK_THROWS(parse("VAL_ 1 X 0 A ;\n"));
  CHECK_THROWS(parse("VAL_ 1 X \"A\" ;\n"));
  CHECK_THROWS(parse("VAL_ 1 X 0 \"unterminated\n"));
  // Environment-variable tables have no message id: skipped, not rejected.
  const Database env = parse(
      "BO_ 1 A: 8 N\n SG_ X : 0|8@1+ (1,0) [0|1] \"\" N\nVAL_ EnvMode 0 \"Off\" 1 \"On\" ;\n");
  CHECK(env.find(1, false)->signals.front().value_names.empty());
}

TEST(dbc, format_signal_appends_value_name) {
  std::istringstream in(R"dbc(
BO_ 1 A: 3 N
 SG_ Gear : 0|8@1+ (1,0) [0|7] "" N
 SG_ Mode : 8|8@1- (1,0) [-128|127] "" N
 SG_ Temp : 16|8@1+ (1,0) [0|255] "degC" N
VAL_ 1 Gear 3 "Drive" ;
VAL_ 1 Mode -1 "Reverse" ;
VAL_ 1 Temp 90 "Hot" ;
)dbc");
  const Database db = Database::parse(in);
  const Message* message = db.find(1, false);
  CHECK(message != nullptr);
  if (message == nullptr) {
    return;
  }
  CanFrame frame;
  frame.len = 3;
  frame.data[0] = 3;
  frame.data[1] = 0xFF;
  frame.data[2] = 90;
  const auto decoded = decode_message(*message, frame);
  CHECK_EQ(decoded.size(), std::size_t{3});
  CHECK(decoded[0].raw.has_value() && *decoded[0].raw == std::int64_t{3});
  CHECK_EQ(format_signal(decoded[0]), std::string("Gear=3 (Drive)"));
  CHECK(decoded[1].raw.has_value() && *decoded[1].raw == std::int64_t{-1});
  CHECK_EQ(format_signal(decoded[1]), std::string("Mode=-1 (Reverse)"));
  CHECK_EQ(format_signal(decoded[2]), std::string("Temp=90 (Hot) degC"));
  const auto physical = decode_signal(signal_of(*message, "Gear"), frame.data.data(), frame.len);
  CHECK(physical.has_value());
  if (physical) {
    CHECK_NEAR(*physical, 3.0, 0.0);
  }
  frame.data[0] = 2;
  const auto unnamed = decode_message(*message, frame);
  CHECK_EQ(format_signal(unnamed[0]), std::string("Gear=2"));
  const char* drive = value_name(signal_of(*message, "Gear"), 3);
  CHECK(drive != nullptr);
  if (drive != nullptr) {
    CHECK_EQ(std::string(drive), std::string("Drive"));
  }
  CHECK(value_name(signal_of(*message, "Gear"), 2) == nullptr);
}
