// The port a board implements.
#pragma once

#include "types.h"

namespace fixa {

struct Edge {
  uint32_t us;
  uint8_t line;  // the number of the pin: PC3 and PB3 are both 3
  bool high;
};

class Hal {
 public:
  virtual ~Hal() = default;
  // Milliseconds since boot; wraps.
  virtual uint32_t NowMs() = 0;
  // Microseconds on the same clock; wraps.
  virtual uint32_t NowUs() = 0;
  // Called over and over while a request waits for samples.
  virtual void Idle() {}

  // Releases everything, then sets up the pins and buses of `config`. Digital
  // pins start high impedance, relays open, analog at code 0, frequencies low.
  // `config` outlives the next call.
  virtual void Configure(const Config& config) = 0;

  virtual void DigitalWrite(const ChannelDef& c, Level level) = 0;
  // The level on the pin, whatever drives it.
  virtual bool DigitalRead(const ChannelDef& c) = 0;
  virtual void RelayWrite(const ChannelDef& c, bool closed) = 0;

  // Analog outputs on the chip: AnalogOut::output, 12 bit codes.
  virtual void AnalogWrite(uint8_t output, uint16_t code) = 0;
  // Outputs 0 and 1 only.
  virtual void AnalogWave(uint8_t output, std::span<const uint16_t> codes,
                          const TimerSetting& sample_clock) = 0;

  // (Re)starts the output now. `pulses` 0 means continuous.
  virtual void FreqStart(uint8_t timer, const TimerSetting& t, uint32_t high,
                         uint32_t pulses) = 0;
  // Changes a running continuous output at the next period boundary.
  virtual void FreqRetune(uint8_t timer, const TimerSetting& t, uint32_t high) = 0;
  // The timer runs at twice the signal frequency: the outputs toggle.
  virtual void FreqQuadrature(uint8_t timer, const TimerSetting& t, bool reverse) = 0;
  virtual void FreqStop(uint8_t timer) = 0;
  // Only meaningful after FreqStart with pulses > 0.
  virtual bool FreqPulsesDone(uint8_t timer) = 0;

  // Both edges of a pin. One pin per line at a time.
  virtual void EdgeEnable(Pin pin, bool on) = 0;
  // The oldest edge not yet seen.
  virtual bool NextEdge(Edge& edge) = 0;
  // Lines, as a mask, that had more edges than fit and were turned off.
  virtual uint32_t FloodedLines() = 0;

  // The oldest scan not yet seen: a code up to kAdcFullCode per ADC slot, and
  // when it was taken.
  virtual bool NextScan(std::span<uint16_t> codes, uint32_t& us) = 0;
  // Volts at kAdcFullCode.
  virtual float AdcFullVolts() = 0;

  // True if the device acknowledged everything. No data: just looks for it.
  virtual bool I2cWrite(const BusDef& bus, uint8_t address, std::span<const uint8_t> data) = 0;
  virtual void SpiWrite(const BusDef& bus, Pin cs, std::span<const uint8_t> data) = 0;

  // One configuration text that survives a power cycle.
  virtual bool StoreConfig(std::string_view text) = 0;
  virtual std::string StoredConfig() = 0;
};

}  // namespace fixa
