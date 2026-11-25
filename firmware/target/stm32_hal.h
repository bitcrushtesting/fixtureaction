#pragma once

#include <array>

#include "hal.h"
#include "stm32g0xx.h"
#include "waveform.h"

namespace fixa {

class Stm32Hal : public Hal {
 public:
  void Init();

  uint32_t NowMs() override;
  void Configure(const Config& config) override;
  void DigitalWrite(const ChannelDef& c, Level level) override;
  bool DigitalRead(const ChannelDef& c) override;
  void RelayWrite(const ChannelDef& c, bool closed) override;
  void AnalogWrite(uint8_t output, uint16_t code) override;
  void AnalogWave(uint8_t output, std::span<const uint16_t> codes,
                  const TimerSetting& sample_clock) override;
  void FreqStart(uint8_t timer, const TimerSetting& t, uint32_t high, uint32_t pulses) override;
  void FreqRetune(uint8_t timer, const TimerSetting& t, uint32_t high) override;
  void FreqQuadrature(uint8_t timer, const TimerSetting& t, bool reverse) override;
  void FreqStop(uint8_t timer) override;
  bool FreqPulsesDone(uint8_t timer) override;
  bool I2cWrite(const BusDef& bus, uint8_t address, std::span<const uint8_t> data) override;
  void SpiWrite(const BusDef& bus, Pin cs, std::span<const uint8_t> data) override;
  bool StoreConfig(std::string_view text) override;
  std::string StoredConfig() override;

 private:
  void StopWave(uint8_t output);
  void ConfigureBus(const BusDef& bus);
  std::array<std::array<uint16_t, kWaveSamples>, 2> wave_{};
};

}  // namespace fixa
