#include <ArduinoJson.h>
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <limits>
#include <sstream>

#include "api.h"
#include "config.h"
#include "sim_hal.h"
#include "thermocouple.h"
#include "waveform.h"

namespace fixa {
namespace {

std::string ReadFile(const char* path) {
  std::stringstream text;
  text << std::ifstream(path).rdbuf();
  return text.str();
}

class Fixture : public testing::Test {
 protected:
  SimHal hal;
  Engine engine{hal};
  Api api{engine, "TEST"};

  void SetUp() override {
    ASSERT_TRUE(engine.Configure(*ParseConfig(ReadFile(DEFAULT_CONFIG))));
    Events();
    Advance(100);
  }

  void Advance(uint32_t ms) {
    for (uint32_t i = 0; i < ms; ++i) ++hal.now_ms, engine.Tick();
  }
  JsonDocument Raw(const std::string& line) {
    JsonDocument doc;
    const std::string text = api.Handle(line);
    EXPECT_FALSE(deserializeJson(doc, text)) << text;
    return doc;
  }
  JsonDocument Call(const std::string& method, const std::string& params = "{}") {
    return Raw(R"({"jsonrpc":"2.0","id":1,"method":")" + method + R"(","params":)" + params +
               "}");
  }
  JsonDocument Get(const std::string& method, const std::string& params = "{}") {
    JsonDocument result;
    result.set(Call(method, params)["result"]);
    return result;
  }
  std::string Kind(const std::string& method, const std::string& params = "{}") {
    return Call(method, params)["error"]["data"]["kind"] | "ok";
  }
  std::string Events() {
    std::string all;
    for (std::string n; !(n = api.NextNotification()).empty();) all += n;
    return all;
  }
};

TEST(Timer, MakesTheClosestFrequency) {
  for (uint32_t max : {65535u, 0xFFFFFFFEu}) {
    for (double hz = 0.1; hz <= 1e6; hz *= 1.37) {
      auto t = ComputeTimer(64'000'000, max, hz);
      ASSERT_TRUE(t) << hz;
      EXPECT_GE(t->period, 2u);
      EXPECT_LE(t->period, max);
      EXPECT_LE(t->prescaler, 65535u);
      // half a count out of at least 64
      EXPECT_NEAR(t->actual_hz / hz, 1, hz > 1000 ? 0.01 : 0.0001) << hz;
    }
  }
  EXPECT_FALSE(ComputeTimer(64'000'000, 65535, 0));
  EXPECT_FALSE(ComputeTimer(64'000'000, 65535, 0.01));
  EXPECT_FALSE(ComputeTimer(64'000'000, 65535, 50e6));
  EXPECT_FALSE(ComputeTimer(64'000'000, 65535, std::nan("")));
}

TEST_F(Fixture, StartsSafe) {
  for (Level l : hal.digital) EXPECT_EQ(l, Level::kHighZ);
  for (bool r : hal.pin) EXPECT_FALSE(r);
  for (uint16_t a : hal.analog) EXPECT_EQ(a, 0);
}

TEST_F(Fixture, Digital) {
  auto r = Call("digital.set", R"({"channel":"DOUT2","level":"high"})");
  EXPECT_STREQ(r["result"]["level"], "high");
  EXPECT_STREQ(r["result"]["pin"], "high");
  EXPECT_EQ(hal.digital[SimHal::kPc0 + 1], Level::kHigh);
  EXPECT_EQ(Kind("digital.set", R"({"channel":"DOUT2","level":"on"})"), "invalid_params");
  EXPECT_EQ(Kind("digital.set", R"({"channel":"DOUT9","level":"low"})"), "not_found");
  EXPECT_EQ(Kind("digital.set", R"({"channel":"RLY1","level":"low"})"), "invalid_params");
  EXPECT_EQ(Kind("digital.set", R"({"channel":"DOUT2"})"), "invalid_params");
}

TEST_F(Fixture, UnknownParametersAreRejected) {
  EXPECT_EQ(Kind("freq.start", R"({"channel":"FREQ1","hz":10,"pulse":3})"), "invalid_params");
  EXPECT_FALSE(hal.freq[0].running);
}

TEST_F(Fixture, PulseTrainTiming) {
  Call("digital.set", R"({"channel":"DOUT1","level":"low"})");
  hal.trace.clear();
  EXPECT_EQ(Kind("digital.pulse",
                 R"({"channel":"DOUT1","level":"high","width_ms":5,"count":2,"period_ms":20})"),
            "ok");
  Advance(100);
  const std::vector<std::pair<uint32_t, Level>> want = {
      {100, Level::kHigh}, {105, Level::kLow}, {120, Level::kHigh}, {125, Level::kLow}};
  EXPECT_EQ(hal.trace, want);
  EXPECT_NE(Events().find(R"("event.done","params":{"channel":"DOUT1")"), std::string::npos);
  EXPECT_EQ(Kind("digital.pulse",
                 R"({"channel":"DOUT1","level":"high","width_ms":5,"count":2,"period_ms":5})"),
            "invalid_params");
  EXPECT_EQ(Kind("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":-5})"),
            "invalid_params");
}

TEST_F(Fixture, OverlappingPulseReturnsToTheOriginalLevel) {
  Call("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":10})");
  Advance(5);
  Call("digital.pulse", R"({"channel":"DOUT1","level":"low","width_ms":10})");
  Advance(20);
  EXPECT_EQ(hal.digital[SimHal::kPc0], Level::kHighZ);
}

TEST_F(Fixture, SetCancelsAPulse) {
  Call("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":10})");
  Call("digital.set", R"({"channel":"DOUT1","level":"high"})");
  Advance(20);
  EXPECT_EQ(hal.digital[SimHal::kPc0], Level::kHigh);
}

TEST_F(Fixture, TimingSurvivesTheMillisecondWrap) {
  SimHal h;
  h.now_ms = 0xFFFFFFFA;
  Engine e(h);
  ASSERT_TRUE(e.Configure(*ParseConfig(ReadFile(DEFAULT_CONFIG))));
  ASSERT_TRUE(e.Apply(PulseDigital{0, Level::kHigh, 10, 1, 0}));
  for (int i = 0; i < 9; ++i) ++h.now_ms, e.Tick();
  EXPECT_EQ(h.digital[SimHal::kPc0], Level::kHigh);
  ++h.now_ms, e.Tick();
  EXPECT_EQ(h.digital[SimHal::kPc0], Level::kHighZ);
}

TEST_F(Fixture, AnalogScalingAndLimits) {
  Call("analog.set", R"({"channel":"AOUT1","volts":1.65})");
  EXPECT_NEAR(hal.analog[0], 2048, 1);
  Call("analog.set", R"({"channel":"AOUT1","volts":3.3})");
  EXPECT_EQ(hal.analog[0], 4095);
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT1","volts":3.4})"), "limit");
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT1","volts":-0.1})"), "limit");
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT1","volts":1e999})"), "limit");
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT1","volts":"1"})"), "invalid_params");
  EXPECT_EQ(hal.analog[0], 4095);
  EXPECT_EQ(engine.Apply(SetAnalog{16, std::numeric_limits<double>::quiet_NaN()}).error().kind,
            ErrorKind::kLimit);
}

TEST_F(Fixture, Waveforms) {
  auto r = Call("analog.wave",
                R"({"channel":"AOUT2","shape":"sine","hz":50,"min_v":1,"max_v":2})");
  EXPECT_NEAR(r["result"]["hz"].as<double>(), 50, 0.01);
  ASSERT_EQ(hal.wave[1].size(), 100u);
  EXPECT_NEAR(*std::ranges::max_element(hal.wave[1]), 2 / 3.3 * 4095, 1);
  EXPECT_NEAR(*std::ranges::min_element(hal.wave[1]), 1 / 3.3 * 4095, 1);
  EXPECT_EQ(Kind("analog.wave",
                 R"({"channel":"AOUT3","shape":"sine","hz":50,"min_v":1,"max_v":2})"),
            "failed_precondition");
  EXPECT_EQ(Kind("analog.wave",
                 R"({"channel":"AOUT1","shape":"sine","hz":50,"min_v":1,"max_v":4})"),
            "limit");
  EXPECT_EQ(Kind("analog.wave",
                 R"({"channel":"AOUT1","shape":"saw","hz":50,"min_v":2,"max_v":1})"),
            "invalid_params");
  Call("analog.set", R"({"channel":"AOUT2","volts":0})");
  EXPECT_TRUE(hal.wave[1].empty());
}

TEST_F(Fixture, FrequencyStartAndRetune) {
  auto r = Call("freq.start", R"({"channel":"FREQ1","hz":1000,"duty":0.25})");
  EXPECT_DOUBLE_EQ(r["result"]["hz"], 1000);
  EXPECT_EQ(hal.freq[0].timer.period, 64000u);
  EXPECT_EQ(hal.freq[0].high, 16000u);
  Call("freq.start", R"({"channel":"FREQ1","hz":2000})");
  EXPECT_EQ(hal.freq[0].starts, 1);
  EXPECT_EQ(hal.freq[0].retunes, 1);
  Call("freq.stop", R"({"channel":"FREQ1"})");
  EXPECT_FALSE(hal.freq[0].running);
  EXPECT_EQ(Kind("freq.start", R"({"channel":"FREQ1","hz":2e6})"), "limit");
  EXPECT_EQ(Kind("freq.start", R"({"channel":"FREQ1","hz":10,"duty":1.5})"), "invalid_params");
}

TEST_F(Fixture, LeavingASlowFrequencyRestarts) {
  Call("freq.start", R"({"channel":"FREQ1","hz":0.1})");
  Call("freq.start", R"({"channel":"FREQ1","hz":1000})");
  EXPECT_EQ(hal.freq[0].starts, 2);
}

TEST_F(Fixture, CountedPulses) {
  Call("freq.start", R"({"channel":"FREQ3","hz":100,"pulses":5})");
  EXPECT_EQ(hal.freq[2].pulses, 5u);
  Advance(49);
  EXPECT_TRUE(hal.freq[2].running);
  Advance(2);
  EXPECT_FALSE(hal.freq[2].running);
  EXPECT_NE(Events().find("FREQ3"), std::string::npos);
  EXPECT_EQ(Kind("freq.start", R"({"channel":"FREQ3","hz":50000,"pulses":5})"), "limit");
  EXPECT_EQ(Kind("freq.start", R"({"channel":"FREQ3","hz":50,"duty":1,"pulses":5})"),
            "invalid_params");
}

TEST_F(Fixture, Sweep) {
  Call("freq.sweep",
       R"({"channel":"FREQ1","from_hz":100,"to_hz":200,"duration_ms":100,"duty":0.3})");
  Advance(50);
  EXPECT_NEAR(hal.freq[0].timer.actual_hz, 150, 0.1);
  Advance(60);
  EXPECT_NEAR(hal.freq[0].timer.actual_hz, 200, 0.1);
  EXPECT_NEAR(hal.freq[0].high * 1.0 / hal.freq[0].timer.period, 0.3, 1e-3);
  EXPECT_EQ(hal.freq[0].starts, 1);
  EXPECT_NE(Events().find("event.done"), std::string::npos);
}

TEST_F(Fixture, Quadrature) {
  auto r = Call("freq.quadrature", R"({"channel":"FREQ2","hz":1000,"reverse":true})");
  EXPECT_DOUBLE_EQ(r["result"]["hz"], 1000);
  EXPECT_DOUBLE_EQ(hal.freq[1].timer.actual_hz, 2000);
  EXPECT_TRUE(hal.freq[1].reverse);
  EXPECT_EQ(Kind("freq.quadrature", R"({"channel":"FREQ1","hz":10})"), "failed_precondition");
  Call("freq.start", R"({"channel":"FREQ2","hz":1000})");
  EXPECT_FALSE(hal.freq[1].quadrature);
}

TEST_F(Fixture, SafeResetsEverything) {
  Call("digital.set", R"({"channel":"DOUT1","level":"high"})");
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  Call("analog.wave", R"({"channel":"AOUT1","shape":"sine","hz":50,"min_v":1,"max_v":2})");
  Call("freq.start", R"({"channel":"FREQ1","hz":1000})");
  Call("digital.pulse", R"({"channel":"DOUT2","level":"high","width_ms":10})");
  Call("system.safe");
  EXPECT_EQ(hal.digital[SimHal::kPc0], Level::kHighZ);
  EXPECT_EQ(hal.digital[SimHal::kPc0 + 1], Level::kHighZ);
  EXPECT_FALSE(hal.pin[16]);
  EXPECT_TRUE(hal.wave[0].empty());
  EXPECT_EQ(hal.analog[0], 0);
  EXPECT_FALSE(hal.freq[0].running);
}

TEST_F(Fixture, LeaseExpiresWithoutRequests) {
  Call("system.lease", R"({"ms":1000})");
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  Advance(900);
  Call("system.ping");
  Advance(900);
  EXPECT_TRUE(hal.pin[16]);
  Advance(100);
  EXPECT_FALSE(hal.pin[16]);
  EXPECT_NE(Events().find(R"("reason":"lease")"), std::string::npos);
  EXPECT_STREQ(Call("system.state")["result"]["last_safe_reason"], "lease");
  EXPECT_EQ(Kind("system.lease", R"({"ms":10})"), "invalid_params");
}

TEST_F(Fixture, GarbageDoesNotRenewTheLease) {
  Call("system.lease", R"({"ms":1000})");
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  Advance(900);
  api.Handle("garbage");
  Advance(100);
  EXPECT_FALSE(hal.pin[16]);
}

TEST_F(Fixture, Interlock) {
  ASSERT_EQ(Kind("profile.load", R"({"name":"motor","interlocks":[["RLY1","RLY2"]]})"), "ok");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY1","closed":true})"), "ok");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY2","closed":true})"), "interlock");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY1","closed":true})"), "ok");
  Advance(100);
  Call("relay.set", R"({"channel":"RLY1","closed":false})");
  Advance(19);
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY2","closed":true})"), "interlock");
  Advance(1);
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY2","closed":true})"), "ok");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY3","closed":true})"), "ok");
}

TEST_F(Fixture, InterlockReleaseTimeHoldsAcrossSafe) {
  Call("profile.load", R"({"name":"motor","interlocks":[["RLY1","RLY2"]]})");
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  Call("system.safe");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY2","closed":true})"), "interlock");
}

TEST_F(Fixture, ProfileLimitsAliasesAndLock) {
  const std::string profile = R"({"name":"p","lock":true,"channels":{
      "AOUT1":{"alias":"battery","min":0.5,"max":2.5},
      "DOUT1":{"alias":"reset","safe":"low"},
      "RLY8":{"enabled":false}}})";
  ASSERT_EQ(Kind("profile.load", profile), "ok");
  EXPECT_EQ(hal.digital[SimHal::kPc0], Level::kLow);
  EXPECT_EQ(Kind("analog.set", R"({"channel":"battery","volts":2})"), "ok");
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT1","volts":2.6})"), "limit");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY8","closed":true})"), "limit");
  Call("digital.set", R"({"channel":"reset","level":"high"})");
  Call("system.safe");
  EXPECT_EQ(hal.digital[SimHal::kPc0], Level::kLow);
  EXPECT_EQ(hal.analog[0], 0);
  // Locked: only the very same profile is accepted, and it changes nothing.
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  EXPECT_EQ(Kind("profile.load", R"({"name":"other"})"), "failed_precondition");
  EXPECT_EQ(Kind("profile.load", profile), "ok");
  EXPECT_TRUE(hal.pin[16]);
}

TEST_F(Fixture, BadProfilesAreRejectedWhole) {
  for (const char* p :
       {R"({})", R"({"name":"x","channels":{"NOPE":{}}})",
        R"({"name":"x","channels":{"AOUT1":{"max":9}}})",
        R"({"name":"x","channels":{"AOUT1":{"min":2,"max":1}}})",
        R"({"name":"x","channels":{"DOUT1":{"max":1}}})",
        R"({"name":"x","channels":{"RLY1":{"safe":"low"}}})",
        R"({"name":"x","channels":{"DOUT1":{"alias":"a"},"DOUT2":{"alias":"a"}}})",
        R"({"name":"x","channels":{"DOUT1":{"alias":"RLY1"}}})",
        R"({"name":"x","channels":[]})", R"({"name":"x","interlocks":[["RLY1"]]})",
        R"({"name":"x","interlocks":[["RLY1","DOUT1"]]})", R"({"name":"x","interlocks":{}})",
        R"({"name":"x","lok":true})"}) {
    EXPECT_NE(Kind("profile.load", p), "ok") << p;
  }
  EXPECT_STREQ(Call("profile.get")["result"]["name"], "");
}

TEST_F(Fixture, SequenceTiming) {
  hal.trace.clear();
  auto r = Call("sequence.run", R"({"repeat":2,"period_ms":50,"steps":[
      {"at_ms":0,"method":"digital.set","params":{"channel":"DOUT1","level":"high"}},
      {"at_ms":10,"method":"digital.set","params":{"channel":"DOUT1","level":"low"}}]})");
  EXPECT_EQ(r["result"]["duration_ms"], 60);
  EXPECT_EQ(Kind("sequence.run", R"({"steps":[
      {"at_ms":0,"method":"freq.stop","params":{"channel":"FREQ1"}}]})"),
            "failed_precondition");
  Advance(100);
  ASSERT_EQ(hal.trace.size(), 4u);
  EXPECT_EQ(hal.trace[1].first - hal.trace[0].first, 10u);
  EXPECT_EQ(hal.trace[2].first, 150u);
  EXPECT_EQ(hal.trace[3].first, 160u);
  EXPECT_NE(Events().find(R"("ok":true)"), std::string::npos);
  EXPECT_EQ(Call("sequence.status")["result"]["running"], false);
}

TEST_F(Fixture, SequenceIsValidatedBeforeItStarts) {
  auto r = Call("sequence.run", R"({"steps":[
      {"at_ms":0,"method":"relay.set","params":{"channel":"RLY1","closed":true}},
      {"at_ms":5,"method":"analog.set","params":{"channel":"AOUT1","volts":9}}]})");
  EXPECT_STREQ(r["error"]["data"]["kind"], "limit");
  EXPECT_EQ(std::string(r["error"]["message"]).rfind("step 1:", 0), 0u);
  Advance(20);
  EXPECT_FALSE(hal.pin[16]);
  for (const char* p :
       {R"({"steps":[]})", R"({"steps":{}})", R"({"steps":[5]})",
        R"({"steps":[{"at_ms":0,"method":"system.safe"}]})",
        R"({"steps":[{"at_ms":9,"method":"freq.stop","params":{"channel":"FREQ1"}},
                     {"at_ms":5,"method":"freq.stop","params":{"channel":"FREQ1"}}]})",
        R"({"repeat":3,"steps":[{"at_ms":9,"method":"freq.stop",
            "params":{"channel":"FREQ1"}}]})"}) {
    EXPECT_NE(Kind("sequence.run", p), "ok") << p;
  }
}

TEST_F(Fixture, InterlockViolationInASequenceGoesSafe) {
  Call("profile.load", R"({"name":"motor","interlocks":[["RLY1","RLY2"]]})");
  Events();
  Call("sequence.run", R"({"steps":[
      {"at_ms":0,"method":"relay.set","params":{"channel":"RLY1","closed":true}},
      {"at_ms":5,"method":"relay.set","params":{"channel":"RLY2","closed":true}}]})");
  Advance(10);
  EXPECT_FALSE(hal.pin[16]);
  EXPECT_FALSE(hal.pin[17]);
  const std::string events = Events();
  EXPECT_NE(events.find(R"("ok":false)"), std::string::npos);
  EXPECT_NE(events.find(R"("reason":"sequence")"), std::string::npos);
}

// NIST ITS-90 tables, mV.
TEST(Thermocouple, MatchesTheTables) {
  struct {
    char type;
    double c, mv;
  } points[] = {{'K', 100, 4.096},   {'K', 1000, 41.276}, {'K', -100, -3.554}, {'K', 0, 0},
                {'J', 100, 5.269},   {'J', 500, 27.393},  {'T', 100, 4.279},   {'T', -100, -3.379},
                {'E', 100, 6.319},   {'E', 500, 37.005},  {'N', 100, 2.774},   {'N', 1000, 36.256},
                {'R', 1000, 10.506}, {'S', 1000, 9.587},  {'B', 1000, 4.834},  {'S', 100, 0.646}};
  for (auto& p : points) EXPECT_NEAR(ThermocoupleMv(p.type, p.c), p.mv, 0.0006) << p.type << p.c;
}

TEST(Thermocouple, InvertsAndIsMonotonic) {
  for (const char type : {'B', 'E', 'J', 'K', 'N', 'R', 'S', 'T'}) {
    double last = -1e9;
    for (double c = ThermocoupleMin(type); c <= ThermocoupleMax(type); c += 5) {
      const double mv = ThermocoupleMv(type, c);
      EXPECT_GT(mv, last) << type << c;
      last = mv;
      EXPECT_NEAR(ThermocoupleCelsius(type, mv), c, 0.02) << type << c;
    }
  }
}

class Bench : public Fixture {
 protected:
  void SetUp() override {
    ASSERT_TRUE(engine.Configure(*ParseConfig(ReadFile(BENCH_CONFIG))));
    Events();
    Advance(100);
  }
  int Dac(int address) {
    const auto& d = hal.i2c[{"I2C1", address}];
    return d.size() == 2 ? d[0] << 8 | d[1] : -1;
  }
};

TEST_F(Bench, Mcp4725) {
  EXPECT_EQ(Dac(0x60), 0);
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT2","volts":1.65})"), "ok");
  EXPECT_EQ(Dac(0x60), 2048);
  // Fast write keeps the two command and two power bits zero.
  Call("analog.set", R"({"channel":"AOUT2","volts":3.299})");
  EXPECT_EQ(Dac(0x60), 4095);
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT2","volts":3.3})"), "limit");
  EXPECT_EQ(Kind("analog.wave",
                 R"({"channel":"AOUT2","shape":"sine","hz":5,"min_v":0,"max_v":1})"),
            "failed_precondition");
  Call("system.safe");
  EXPECT_EQ(Dac(0x60), 0);
}

TEST_F(Bench, Mcp4822) {
  // x2.5 amplifier: 5.12 V is half of 4.096 V. Output A, gain 2, on.
  Call("analog.set", R"({"channel":"AOUT3","volts":5.12})");
  const std::vector<uint8_t> want = {0x18, 0x00};
  EXPECT_EQ(hal.spi[16 + 4], want);
}

TEST_F(Bench, ActiveLowRelay) {
  EXPECT_TRUE(hal.pin[32 + 7]);
  Call("relay.set", R"({"channel":"RLY4","closed":true})");
  EXPECT_FALSE(hal.pin[32 + 7]);
  Call("system.safe");
  EXPECT_TRUE(hal.pin[32 + 7]);
}

TEST_F(Bench, ThermocoupleVoltage) {
  auto r = Call("thermocouple.set", R"({"channel":"TC1","celsius":1000,"cold_junction_c":20})");
  // 41.276 - 0.798 mV; a DAC step is 16 uV at the DUT
  EXPECT_NEAR(r["result"]["emf_mv"].as<double>(), 40.478, 0.009);
  const double emf = Dac(0x61) * 3.3 / 4096 * 0.02 * 1000 - 6;
  EXPECT_NEAR(emf, 40.478, 0.009);
  // Below ambient thanks to the bias.
  EXPECT_EQ(Kind("thermocouple.set", R"({"channel":"TC1","celsius":-50})"), "ok");
  EXPECT_EQ(Kind("thermocouple.set", R"({"channel":"TC1","celsius":1372})"), "ok");
  EXPECT_EQ(Kind("thermocouple.set", R"({"channel":"TC1","celsius":1500})"), "limit");
  EXPECT_EQ(Kind("thermocouple.set", R"({"channel":"TC1","celsius":20,"cold_junction_c":200})"),
            "limit");
  EXPECT_EQ(Kind("thermocouple.set", R"({"channel":"AOUT1","celsius":20})"), "invalid_params");
  Call("system.safe");
  EXPECT_NEAR(Call("system.state")["result"]["channels"][11]["emf_mv"].as<double>(), 0, 0.009);
}

TEST_F(Bench, ThermocoupleRamp) {
  Call("thermocouple.set", R"({"channel":"TC1","celsius":100})");
  const int low = Dac(0x61);
  EXPECT_EQ(Kind("thermocouple.ramp", R"({"channel":"TC1","to_c":200,"duration_ms":1000})"),
            "ok");
  Advance(500);
  EXPECT_GT(Dac(0x61), low);
  EXPECT_NEAR(engine.state(11).celsius, 150, 3);
  Advance(600);
  EXPECT_DOUBLE_EQ(engine.state(11).celsius, 200);
  EXPECT_NE(Events().find("event.done"), std::string::npos);
  const int writes = hal.i2c_writes;
  Advance(200);
  EXPECT_EQ(hal.i2c_writes, writes);
}

TEST_F(Bench, DeadDeviceIsReportedAndRetriedUntilSafe) {
  Call("analog.set", R"({"channel":"AOUT2","volts":2})");
  Events();
  hal.i2c_broken = true;
  EXPECT_EQ(Kind("analog.set", R"({"channel":"AOUT2","volts":1})"), "hardware");
  Call("system.safe");
  Advance(300);
  EXPECT_NE(Dac(0x60), 0);
  const std::string events = Events();
  EXPECT_NE(events.find("event.fault"), std::string::npos);
  EXPECT_EQ(events.find("AOUT2"), events.rfind("AOUT2"));  // once, not per retry
  EXPECT_EQ(Call("system.state")["result"]["channels"][9]["fault"], true);
  EXPECT_EQ(Call("config.get")["result"]["devices"][0]["present"], false);
  hal.i2c_broken = false;
  Advance(200);
  EXPECT_EQ(Dac(0x60), 0);
  EXPECT_TRUE(Call("system.state")["result"]["channels"][9]["fault"].isNull());
}

TEST_F(Bench, FailingRampGoesSafe) {
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  Call("thermocouple.ramp", R"({"channel":"TC1","to_c":200,"duration_ms":1000})");
  Advance(100);
  hal.i2c_broken = true;
  Advance(100);
  EXPECT_FALSE(hal.pin[32 + 4]);
  EXPECT_NE(Events().find(R"("reason":"hardware")"), std::string::npos);
}

TEST_F(Bench, BusScan) {
  EXPECT_EQ(Call("bus.scan", R"({"bus":"I2C1"})")["result"]["addresses"].size(), 3u);
  EXPECT_EQ(Kind("bus.scan", R"({"bus":"SPI1"})"), "not_found");
}

TEST_F(Fixture, ConfigLoadReplacesEverything) {
  Call("relay.set", R"({"channel":"RLY1","closed":true})");
  auto r = Call("config.load", R"({"config":)" + ReadFile(BENCH_CONFIG) + "}");
  EXPECT_EQ(r["result"]["channels"], 14) << r["error"]["message"].as<std::string>();
  EXPECT_EQ(r["result"]["devices"][0]["present"], true);
  EXPECT_FALSE(hal.pin[16]);
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY8","closed":true})"), "not_found");
  EXPECT_EQ(Call("config.get")["result"]["config"]["name"], "bench");
  EXPECT_TRUE(hal.stored.empty());
}

TEST_F(Fixture, RelaysThatOpenedByReconfigurationStayInterlocked) {
  Call("config.load", R"({"config":)" + ReadFile(BENCH_CONFIG) + "}");
  Call("profile.load", R"({"name":"p","interlocks":[["RLY1","RLY2"]]})");
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY1","closed":true})"), "interlock");
  Advance(20);
  EXPECT_EQ(Kind("relay.set", R"({"channel":"RLY1","closed":true})"), "ok");
}

TEST_F(Fixture, SavedConfigIsUsedAtBoot) {
  Call("config.load", R"({"save":true,"config":)" + ReadFile(BENCH_CONFIG) + "}");
  Engine e2(hal);
  Api a2(e2, "X");
  a2.Boot();
  EXPECT_EQ(a2.config_source(), "stored");
  EXPECT_EQ(e2.config().name, "bench");
  EXPECT_EQ(e2.config().crc, engine.config().crc);
  a2.Handle(R"({"jsonrpc":"2.0","id":1,"method":"config.erase"})");
  Engine e3(hal);
  Api a3(e3, "X");
  a3.Boot();
  EXPECT_EQ(a3.config_source(), "builtin");
}

TEST_F(Fixture, BrokenSavedConfigFallsBackAndSaysSo) {
  hal.stored = R"({"name":"old","channels":[{"id":"X","type":"nope"}]})";
  Engine e(hal);
  Api a(e, "X");
  a.Boot();
  EXPECT_EQ(a.config_source(), "builtin");
  EXPECT_NE(a.config_error().find("stored: channels 'X'"), std::string::npos);
  EXPECT_FALSE(e.config().channels.empty());
}

TEST_F(Fixture, LockedProfileProtectsTheConfig) {
  Call("profile.load", R"({"name":"p","lock":true})");
  EXPECT_EQ(Kind("config.load", R"({"config":)" + ReadFile(BENCH_CONFIG) + "}"),
            "failed_precondition");
  EXPECT_EQ(Kind("config.load", R"({"config":)" + ReadFile(DEFAULT_CONFIG) + "}"), "ok");
  EXPECT_EQ(Kind("config.load", R"({"save":true,"config":)" + ReadFile(DEFAULT_CONFIG) + "}"),
            "failed_precondition");
  EXPECT_EQ(Kind("config.erase"), "failed_precondition");
  EXPECT_EQ(engine.profile().lock, true);
}

TEST_F(Fixture, BadConfigsChangeNothing) {
  const std::string i2c = R"("buses":[{"id":"I2C1","scl":"PB6","sda":"PB7"}],)";
  auto ch = [](const std::string& c) { return R"({"name":"x","channels":[)" + c + "]}"; };
  const std::string bad[] = {
      "{}",
      R"({"name":"x","chanels":[]})",
      R"({"name":"x","channels":{}})",
      R"({"name":"x","vdd":5})",
      ch("5"),
      ch(R"({"id":"A","type":"digital"})"),
      ch(R"({"id":"A","type":"digital","pin":"PA11"})"),   // USB
      ch(R"({"id":"A","type":"digital","pin":"PA13"})"),   // SWD
      ch(R"({"id":"A","type":"digital","pin":"PA2"})"),    // ST-LINK
      ch(R"({"id":"A","type":"digital","pin":"PC13"})"),   // button
      ch(R"({"id":"A","type":"digital","pin":"PB16"})"),
      ch(R"({"id":"A","type":"digital","pin":"PB1x"})"),
      ch(R"({"id":"A","type":"digital","pin":"PB01"})"),
      ch(R"({"id":"A","type":"digital","pin":"PZ1"})"),
      ch(R"({"id":"A","type":"digital","pin":""})"),
      ch(R"({"id":"A b","type":"digital","pin":"PB1"})"),
      ch(R"({"id":"A","type":"digital","pin":"PB1","active":"low"})"),
      ch(R"({"id":"A","type":"digital","pin":"PB1"},{"id":"A","type":"relay","pin":"PB2"})"),
      ch(R"({"id":"A","type":"digital","pin":"PB1"},{"id":"B","type":"relay","pin":"PB1"})"),
      ch(R"({"id":"A","type":"analog","pin":"PB1"})"),
      ch(R"({"id":"A","type":"analog"})"),
      ch(R"({"id":"A","type":"analog","device":"nope"})"),
      ch(R"({"id":"A","type":"analog","pin":"PA4","min":2,"max":1})"),
      ch(R"({"id":"A","type":"freq","pin":"PB1"})"),
      ch(R"({"id":"A","type":"freq","pin":"PA0","pin_b":"PA7"})"),
      ch(R"({"id":"A","type":"thermocouple","pin":"PA4","couple":"X","gain":0.02})"),
      ch(R"({"id":"A","type":"thermocouple","pin":"PA4","couple":"","gain":0.02})"),
      ch(R"({"id":"A","type":"thermocouple","pin":"PA4","couple":"K","gain":0})"),
      ch(R"({"id":"A","type":"thermocouple","pin":"PA4","couple":"K","gain":0.02,"safe_c":-100})"),
      R"({"name":"x","buses":[{"id":"I2C1","scl":"PB6","sda":"PB9"}]})",
      R"({"name":"x","buses":[{"id":"I2C1","scl":"PB6","sda":"PB7","hz":1000000}]})",
      R"({"name":"x","buses":[{"id":"I2C3","scl":"PB6","sda":"PB7"}]})",
      R"({"name":"x","buses":[{"id":"SPI1","scl":"PB3","sda":"PB5"}]})",
      R"({"name":"x",)" + i2c + R"("devices":[{"id":"d","type":"mcp4725","bus":"I2C1","address":32}]})",
      R"({"name":"x",)" + i2c + R"("devices":[{"id":"d","type":"mcp4725","bus":"I2C2","address":96}]})",
      R"({"name":"x",)" + i2c + R"("devices":[{"id":"d","type":"mcp4822","bus":"I2C1","cs":"PB1"}]})",
      R"({"name":"x",)" + i2c + R"("devices":[{"id":"d","type":"mcp4725","bus":"I2C1","address":96},
          {"id":"e","type":"mcp4725","bus":"I2C1","address":96}]})",
      R"({"name":"x",)" + i2c + R"("channels":[{"id":"A","type":"digital","pin":"PB6"}]})",
      R"({"name":"x",)" + i2c + R"("devices":[{"id":"d","type":"mcp4725","bus":"I2C1","address":96}],
          "channels":[{"id":"A","type":"analog","device":"d"},{"id":"B","type":"analog","device":"d"}]})",
  };
  for (const std::string& c : bad)
    EXPECT_EQ(Kind("config.load", R"({"config":)" + c + "}"), "invalid_params") << c;
  EXPECT_EQ(engine.config().name, "nucleo-default");
}

TEST(Builtin, IsValid) {
  auto config = ParseConfig(kBuiltinConfig);
  ASSERT_TRUE(config) << config.error().message;
}

TEST_F(Fixture, JsonRpcEnvelope) {
  EXPECT_EQ(Raw("{oops")["error"]["code"], -32700);
  EXPECT_EQ(Raw(R"({"id":1,"method":"system.ping"})")["error"]["code"], -32600);
  EXPECT_EQ(Raw("[]")["error"]["code"], -32600);
  EXPECT_EQ(Raw("5")["error"]["code"], -32600);
  EXPECT_EQ(Call("nope")["error"]["code"], -32601);
  EXPECT_EQ(Raw(R"({"jsonrpc":"2.0","id":"a","method":"system.ping"})")["id"], "a");
  EXPECT_EQ(api.Handle(R"({"jsonrpc":"2.0","method":"system.ping"})"), "");
  EXPECT_EQ(api.Handle(""), "");
  EXPECT_EQ(Raw(R"([{"jsonrpc":"2.0","id":1,"method":"system.ping"},
                    {"jsonrpc":"2.0","method":"system.ping"},
                    {"jsonrpc":"2.0","id":2,"method":"system.ping"}])")
                .size(),
            2u);
  EXPECT_EQ(Kind("system.ping", "[1]"), "invalid_params");
}

TEST_F(Fixture, Introspection) {
  EXPECT_EQ(Call("system.channels")["result"]["channels"].size(), 29u);
  EXPECT_EQ(Call("system.state")["result"]["channels"].size(), 29u);
  EXPECT_GT(Call("rpc.methods")["result"]["methods"].size(), 20u);
  EXPECT_STREQ(Call("system.identify")["result"]["serial"], "TEST");
}

TEST(Lines, OverlongLinesAreDropped) {
  LineBuffer b;
  for (size_t i = 0; i < kMaxLine + 10; ++i) EXPECT_FALSE(b.Feed('x'));
  EXPECT_TRUE(b.Feed('\n'));
  EXPECT_TRUE(b.overflow());
  b.Clear();
  b.Feed('a');
  EXPECT_FALSE(b.Feed('\r'));
  EXPECT_TRUE(b.Feed('\n'));
  EXPECT_EQ(b.line(), "a");
}

// Wired: PC0 (DOUT1) to PC8 (IN1), PA4 (AOUT1) to PA1 (AIN1).
TEST_F(Fixture, EdgeCapture) {
  EXPECT_EQ(Kind("edge.read", R"({"channel":"DOUT1"})"), "invalid_params");
  EXPECT_EQ(Kind("edge.start", R"({"channel":"AIN1"})"), "invalid_params");
  Call("edge.start", R"({"channel":"IN1"})");
  Call("digital.set", R"({"channel":"DOUT1","level":"low"})");
  Call("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":5,"count":4,"period_ms":20})");
  Advance(100);
  auto r = Get("edge.read", R"({"channel":"IN1","count":3,"offset":1})");
  EXPECT_EQ(r["rising"], 4);
  EXPECT_EQ(r["falling"], 4);
  EXPECT_NEAR(r["hz"], 50, 1e-9);
  EXPECT_NEAR(r["duty"], 0.25, 1e-9);
  EXPECT_EQ(r["min_high_us"], 5000);
  EXPECT_EQ(r["max_low_us"], 15000);
  EXPECT_EQ(r["edges"].size(), 3u);
  EXPECT_EQ(r["edges"][0]["us"], 5000);
  EXPECT_STREQ(r["edges"][0]["to"], "low");
  Call("edge.stop", R"({"channel":"IN1"})");
  EXPECT_EQ(hal.edges_on, 0u);
  EXPECT_EQ(Call("edge.read", R"({"channel":"IN1"})")["result"]["rising"], 4);
}

TEST_F(Fixture, EdgeCaptureEndsByItself) {
  Call("digital.set", R"({"channel":"DOUT1","level":"low"})");
  Call("edge.start", R"({"channel":"IN1","duration_ms":30})");
  Call("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":5,"count":4,"period_ms":20})");
  Advance(100);
  EXPECT_EQ(Call("edge.read", R"({"channel":"IN1"})")["result"]["rising"], 2);
  EXPECT_NE(Events().find(R"("event.done","params":{"channel":"IN1")"), std::string::npos);
  EXPECT_EQ(hal.edges_on, 0u);
}

TEST_F(Fixture, EdgeTimesSurviveTheWrap) {
  // 5 ms before 2^32 us, coming there in steps as the main loop would.
  while (hal.now_ms < 4'294'962) {
    hal.now_ms = std::min<uint32_t>(hal.now_ms + 60'000, 4'294'962);
    engine.Tick();
  }
  Call("edge.start", R"({"channel":"IN1"})");
  hal.SetInput(40, true);
  Advance(20);
  hal.SetInput(40, false);
  Advance(1);
  EXPECT_EQ(Call("edge.read", R"({"channel":"IN1"})")["result"]["max_high_us"], 20000);
}

TEST_F(Fixture, FloodIsReported) {
  Call("edge.start", R"({"channel":"IN1"})");
  hal.flooded = 1 << 8;
  Advance(1);
  auto r = Get("edge.read", R"({"channel":"IN1"})");
  EXPECT_EQ(r["flooded"], true);
  EXPECT_EQ(r["capturing"], false);
  EXPECT_EQ(hal.edges_on, 0u);
  Call("measure.latency", R"({"stimulus":{"channel":"IN1","edge":"any"},
                              "response":{"channel":"IN2","edge":"any"},"timeout_ms":100})");
  hal.flooded = 1 << 9;
  Advance(1);
  EXPECT_STREQ(Call("measure.result")["result"]["status"], "aborted");
}

TEST_F(Fixture, AdcRead) {
  Call("analog.set", R"({"channel":"AOUT1","volts":1.5})");
  auto r = Get("adc.read", R"({"channel":"AIN1","ms":50})");
  EXPECT_NEAR(r["volts"], 1.5, 0.001);
  EXPECT_NEAR(r["ac_rms_v"], 0, 0.001);
  EXPECT_EQ(r["samples"], 50);
  EXPECT_EQ(Kind("adc.read", R"({"channel":"AIN1","ms":101})"), "invalid_params");
  EXPECT_EQ(Kind("adc.read", R"({"channel":"AOUT1"})"), "invalid_params");
  // A square wave: 1 V +- 0.5 V.
  hal.idle = [this] {
    ++hal.now_ms;
    hal.analog[0] = static_cast<uint16_t>((hal.now_ms / 10 % 2 ? 1.5 : 0.5) / 3.3 * 4095);
  };
  r = Get("adc.read", R"({"channel":"AIN1","ms":40})");
  EXPECT_NEAR(r["volts"], 1.0, 0.002);
  EXPECT_NEAR(r["ac_rms_v"], 0.5, 0.002);
  EXPECT_NEAR(r["rms_v"], std::sqrt(1.25), 0.002);
  EXPECT_NEAR(r["max_v"], 1.5, 0.002);
  // Time that passes while waiting still counts for the lease and pulses.
  Call("digital.pulse", R"({"channel":"DOUT1","level":"high","width_ms":5})");
  Call("adc.read", R"({"channel":"AIN1","ms":40})");
  EXPECT_NE(Events().find("event.done"), std::string::npos);
}

TEST_F(Fixture, AdcCapture) {
  Call("adc.capture", R"({"channel":"AIN1","count":20,"every_ms":2})");
  Call("sequence.run", R"({"steps":[{"at_ms":20,"method":"analog.set",
        "params":{"channel":"AOUT1","volts":2}}]})");
  Advance(30);
  EXPECT_EQ(Call("adc.fetch", R"({"channel":"AIN1"})")["result"]["captured"], 15);
  Advance(20);
  EXPECT_NE(Events().find(R"("event.done","params":{"channel":"AIN1")"), std::string::npos);
  auto r = Get("adc.fetch", R"({"channel":"AIN1","offset":5,"count":10})");
  ASSERT_EQ(r["volts"].size(), 10u);
  EXPECT_NEAR(r["volts"][3], 0, 0.001);
  EXPECT_NEAR(r["volts"][6], 2, 0.001);
  EXPECT_EQ(Kind("adc.capture", R"({"channel":"AIN1","count":2001})"), "limit");
  EXPECT_EQ(Kind("adc.capture", R"({"channel":"AIN1","count":2000})"), "ok");
  EXPECT_EQ(Kind("adc.capture", R"({"channel":"AIN1","count":0})"), "invalid_params");
  EXPECT_EQ(Kind("adc.fetch", R"({"channel":"AIN1","count":251})"), "invalid_params");
}

TEST_F(Fixture, LatencyOfAnAction) {
  const char* edge = R"({"stimulus":{"method":"digital.set","params":{"channel":"DOUT1","level":"high"}},
                         "response":{"channel":"IN2","edge":"rising"},"timeout_ms":100})";
  EXPECT_STREQ(Call("measure.latency", edge)["result"]["status"], "running");
  EXPECT_EQ(Kind("measure.latency", edge), "failed_precondition");
  Advance(3);
  hal.us = 250;
  hal.SetInput(41, true);
  hal.us = 0;
  Advance(1);
  auto r = Get("measure.result");
  EXPECT_STREQ(r["status"], "done");
  EXPECT_EQ(r["latency_us"], 3250);
  EXPECT_NE(Events().find("event.measure"), std::string::npos);
  EXPECT_EQ(hal.edges_on, 0u);
  // No response.
  Call("digital.set", R"({"channel":"DOUT1","level":"low"})");
  Call("measure.latency", edge);
  Advance(101);
  r = Get("measure.result");
  EXPECT_STREQ(r["status"], "timeout");
  EXPECT_STREQ(r["detail"], "no response");
  // Going safe is not a response of the DUT.
  Call("measure.latency", edge);
  Call("system.safe");
  EXPECT_STREQ(Call("measure.result")["result"]["status"], "aborted");
}

TEST_F(Fixture, LatencyOfAnAnalogResponse) {
  const char* below = R"({"stimulus":{"method":"relay.set","params":{"channel":"RLY1","closed":true}},
                          "response":{"channel":"AIN1","below_v":1},"timeout_ms":1000})";
  EXPECT_EQ(Kind("measure.latency", below), "failed_precondition");
  EXPECT_FALSE(engine.state(8).closed);
  hal.analog[0] = 3000;
  Advance(2);
  EXPECT_EQ(Kind("measure.latency", below), "ok");
  Advance(40);
  hal.analog[0] = 100;
  Advance(2);
  auto r = Get("measure.result");
  EXPECT_NEAR(r["latency_us"], 41000, 1000);
  EXPECT_EQ(r["resolution_us"], 1000);
}

TEST_F(Fixture, LatencyUntilASignalStops) {
  // As a charge pump: toggling means alive.
  const char* quiet = R"({"stimulus":{"method":"relay.set","params":{"channel":"RLY1","closed":true}},
                          "response":{"channel":"IN2","quiet_ms":50},"timeout_ms":500})";
  auto toggle = [this](int ms) {
    for (int i = 0; i < ms; i += 10) {
      hal.SetInput(41, !hal.input[41]);
      Advance(10);
    }
  };
  Call("measure.latency", quiet);
  EXPECT_FALSE(engine.state(8).closed) << "must see the signal alive first";
  toggle(100);
  EXPECT_TRUE(engine.state(8).closed);
  Advance(100);
  auto r = Get("measure.result");
  EXPECT_STREQ(r["status"], "done");
  EXPECT_NEAR(r["latency_us"], 90000, 1000);
  // Never alive: the relay is not touched.
  Call("relay.set", R"({"channel":"RLY1","closed":false})");
  Call("measure.latency", quiet);
  Advance(501);
  EXPECT_STREQ(Call("measure.result")["result"]["status"], "timeout");
  EXPECT_FALSE(engine.state(8).closed);
}

TEST_F(Fixture, LatencyBetweenEdges) {
  // From the last edge of one signal to an edge of another.
  Call("measure.latency", R"({"stimulus":{"channel":"IN1","edge":"any","pick":"last"},
                              "response":{"channel":"IN2","edge":"falling"},"timeout_ms":500})");
  hal.SetInput(41, true);  // not falling
  for (int i = 0; i < 5; ++i) {
    hal.SetInput(40, !hal.input[40]);
    Advance(10);
  }
  Advance(20);
  hal.SetInput(41, false);
  Advance(1);
  EXPECT_EQ(Call("measure.result")["result"]["latency_us"], 30000);
  // The width of a pulse, on one channel.
  Call("measure.latency", R"({"stimulus":{"channel":"IN1","edge":"rising"},
                              "response":{"channel":"IN1","edge":"falling"},"timeout_ms":500})");
  hal.SetInput(40, false);
  Advance(5);
  hal.SetInput(40, true);
  Advance(7);
  hal.SetInput(40, false);
  Advance(1);
  EXPECT_EQ(Call("measure.result")["result"]["latency_us"], 7000);
}

TEST_F(Fixture, LatencyIsChecked) {
  auto kind = [this](std::string s, std::string r, int ms = 100) {
    return Kind("measure.latency", R"({"stimulus":)" + s + R"(,"response":)" + r +
                                       R"(,"timeout_ms":)" + std::to_string(ms) + "}");
  };
  const std::string in = R"({"channel":"IN1","edge":"any"})";
  EXPECT_EQ(kind(in, in, 0), "invalid_params");
  EXPECT_EQ(kind(in, R"({"channel":"IN1"})"), "invalid_params");
  EXPECT_EQ(kind(in, R"({"channel":"IN1","edge":"any","above_v":1})"), "invalid_params");
  EXPECT_EQ(kind(in, R"({"channel":"AIN1","edge":"any"})"), "invalid_params");
  EXPECT_EQ(kind(in, R"({"channel":"IN1","above_v":1})"), "invalid_params");
  EXPECT_EQ(kind(in, R"({"channel":"IN1","quiet_ms":100})"), "invalid_params");
  EXPECT_EQ(kind(R"({"channel":"DOUT1","edge":"any"})", in), "invalid_params");
  EXPECT_EQ(kind(R"({"method":"system.safe"})", in), "invalid_params");
  EXPECT_EQ(kind(R"({"method":"analog.set","params":{"channel":"AOUT1","volts":9}})", in), "limit");
  EXPECT_EQ(kind(R"({"method":"relay.set","params":{"channel":"RLY1","closed":true},"edge":"any"})", in),
            "invalid_params");
}

TEST(Config, Inputs) {
  auto error = [](const std::string& channels) {
    auto c = ParseConfig(R"({"name":"x","channels":[)" + channels + "]}");
    return c ? std::string("ok") : c.error().message;
  };
  const std::string out = R"({"id":"D","type":"digital","pin":"PC3"},)";
  EXPECT_EQ(error(out + R"({"id":"I","type":"input","monitor":"D"})"), "ok");
  EXPECT_NE(error(out + R"({"id":"I","type":"input","monitor":"D","pull":"up"})"), "ok");
  EXPECT_NE(error(out + R"({"id":"I","type":"input","monitor":"X"})"), "ok");
  EXPECT_NE(error(out + R"({"id":"I","type":"adc","monitor":"D"})"), "ok");
  EXPECT_NE(error(out + R"({"id":"I","type":"input","pin":"PC3"})"), "ok");
  // The same interrupt line.
  EXPECT_NE(error(R"({"id":"A","type":"input","pin":"PC3"},{"id":"B","type":"input","pin":"PB3"})"), "ok");
  EXPECT_NE(error(R"({"id":"A","type":"adc","pin":"PC0"})"), "ok");
  EXPECT_EQ(error(R"({"id":"O","type":"analog","pin":"PA4"},{"id":"A","type":"adc","monitor":"O"})"), "ok");
  EXPECT_NE(error(R"({"id":"O","type":"analog","pin":"PA8"},{"id":"A","type":"adc","monitor":"O"})"), "ok");
  EXPECT_NE(error(R"({"id":"A","type":"adc","pin":"PA1","gain":0})"), "ok");
}

}  // namespace
}  // namespace fixa
