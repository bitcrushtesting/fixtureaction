// Hardware for the host: remembers what was written, and lets time pass.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <deque>
#include <functional>
#include <map>
#include <utility>
#include <vector>

#include "hal.h"

namespace fixa {

struct SimHal : Hal {
  struct Freq {
    TimerSetting timer;
    uint32_t high = 0;
    uint32_t pulses = 0;
    bool running = false;
    bool quadrature = false;
    bool reverse = false;
    int starts = 0;
    int retunes = 0;
    double done_ms = 0;
  };
  uint32_t now_ms = 0;
  std::array<Level, 64> digital{};  // by pin
  std::array<bool, 64> pin{};       // relay drive level by pin
  std::array<uint16_t, 4> analog{};
  std::array<std::vector<uint16_t>, 4> wave;
  std::array<Freq, 4> freq;
  // (time, level) of every write to PC0
  std::vector<std::pair<uint32_t, Level>> trace;
  // the last bytes by bus and address, or by chip select
  std::map<std::pair<std::string, int>, std::vector<uint8_t>> i2c;
  std::map<int, std::vector<uint8_t>> spi;
  bool i2c_broken = false;
  int i2c_writes = 0;
  std::string stored;
  uint32_t us = 0;  // within the millisecond
  std::function<void()> idle;
  // Jumpers: an output pin wired to an input pin.
  std::map<Pin, Pin> wires = {{32, 40}};  // PC0 to PC8
  std::array<bool, 64> input{};
  uint64_t edges_on = 0;
  std::deque<Edge> edges;
  uint32_t flooded = 0;
  std::vector<ChannelDef> adc;
  uint32_t scanned_ms = 0;
  std::array<double, 64> pin_volts{};  // PA1 is wired to PA4
  static constexpr double kVdd = 3.3;

  static constexpr Pin kPc0 = 32;

  uint32_t NowMs() override { return now_ms; }
  uint32_t NowUs() override { return now_ms * 1000 + us; }
  void Idle() override {
    if (idle) {
      idle();
    } else {
      ++now_ms;
    }
  }
  void EdgeEnable(Pin p, bool on) override {
    const uint64_t bit = uint64_t{1} << p;
    edges_on = on ? edges_on | bit : edges_on & ~bit;
  }
  bool NextEdge(Edge& e) override {
    if (edges.empty()) return false;
    e = edges.front();
    edges.pop_front();
    return true;
  }
  uint32_t FloodedLines() override { return std::exchange(flooded, 0); }
  void SetInput(Pin p, bool high) {
    if (input[p] == high) return;
    input[p] = high;
    if (edges_on & (uint64_t{1} << p))
      edges.push_back({NowUs(), static_cast<uint8_t>(p % 16), high});
  }
  // The pin of an output changed: for its monitor, and over a jumper.
  void Drive(Pin p, bool high) {
    SetInput(p, high);
    if (auto it = wires.find(p); it != wires.end()) SetInput(it->second, high);
  }
  double Volts(const ChannelDef& c) const {
    if (c.pin == 4 || c.pin == 1) return analog[0] / 4095.0 * kVdd;
    if (c.pin == 5) return analog[1] / 4095.0 * kVdd;
    return pin_volts[c.pin];
  }
  bool NextScan(std::span<uint16_t> codes, uint32_t& at) override {
    // Once per millisecond, without a backlog after a jump in time.
    if (scanned_ms == now_ms) return false;
    scanned_ms = now_ms;
    for (size_t i = 0; i < codes.size(); ++i)
      codes[i] = static_cast<uint16_t>(
          std::lround(std::clamp(Volts(adc[i]) / kVdd, 0.0, 1.0) * kAdcFullCode));
    at = NowUs();
    return true;
  }
  float AdcFullVolts() override { return static_cast<float>(kVdd); }
  void Configure(const Config& config) override {
    adc.clear();
    for (const ChannelDef& c : config.channels)
      if (c.kind == Kind::kAdc) adc.push_back(c);
    edges.clear();
    edges_on = 0;
    input.fill(false);
    digital.fill(Level::kHighZ);
    analog.fill(0);
    for (auto& f : freq) f = {};
    for (auto& w : wave) w.clear();
  }
  void DigitalWrite(const ChannelDef& c, Level l) override {
    digital[c.pin] = l;
    if (l != Level::kHighZ) Drive(c.pin, l == Level::kHigh);
    if (c.pin == kPc0) trace.emplace_back(now_ms, l);
  }
  bool DigitalRead(const ChannelDef& c) override {
    return c.kind == Kind::kInput ? input[c.pin] : digital[c.pin] == Level::kHigh;
  }
  void RelayWrite(const ChannelDef& c, bool closed) override {
    pin[c.pin] = closed != c.active_low;
    Drive(c.pin, pin[c.pin]);
  }
  void AnalogWrite(uint8_t i, uint16_t code) override {
    analog[i] = code;
    wave[i].clear();
  }
  void AnalogWave(uint8_t i, std::span<const uint16_t> codes, const TimerSetting&) override {
    wave[i].assign(codes.begin(), codes.end());
  }
  void FreqStart(uint8_t i, const TimerSetting& t, uint32_t high, uint32_t pulses) override {
    Freq& f = freq[i];
    f.timer = t;
    f.high = high;
    f.pulses = pulses;
    f.running = true;
    f.quadrature = false;
    ++f.starts;
    f.done_ms = now_ms + std::ceil(pulses * 1000.0 / t.actual_hz);
  }
  void FreqRetune(uint8_t i, const TimerSetting& t, uint32_t high) override {
    freq[i].timer = t;
    freq[i].high = high;
    ++freq[i].retunes;
  }
  void FreqQuadrature(uint8_t i, const TimerSetting& t, bool reverse) override {
    freq[i].timer = t;
    freq[i].running = true;
    freq[i].quadrature = true;
    freq[i].reverse = reverse;
  }
  void FreqStop(uint8_t i) override { freq[i].running = false; }
  bool FreqPulsesDone(uint8_t i) override { return now_ms >= freq[i].done_ms; }

  // MCP4725s at 0x60 to 0x62.
  bool I2cWrite(const BusDef& bus, uint8_t address, std::span<const uint8_t> data) override {
    if (i2c_broken || address < 0x60 || address > 0x62) return false;
    if (data.empty()) return true;
    ++i2c_writes;
    i2c[{bus.id, address}].assign(data.begin(), data.end());
    return true;
  }
  void SpiWrite(const BusDef&, Pin cs, std::span<const uint8_t> data) override {
    spi[cs].assign(data.begin(), data.end());
  }
  bool StoreConfig(std::string_view text) override {
    stored = text;
    return true;
  }
  std::string StoredConfig() override { return stored; }
};

}  // namespace fixa
