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
  uint32_t NowUs() override;
  void Idle() override;
  void EdgeEnable(Pin pin, bool on) override;
  bool NextEdge(Edge& edge) override;
  uint32_t FloodedLines() override;
  bool NextScan(std::span<uint16_t> codes, uint32_t& us) override;
  float AdcFullVolts() override { return full_volts_; }
  bool I2cWrite(const BusDef& bus, uint8_t address, std::span<const uint8_t> data) override;
  void SpiWrite(const BusDef& bus, Pin cs, std::span<const uint8_t> data) override;
  bool StoreConfig(std::string_view text) override;
  std::string StoredConfig() override;

 private:
  void StopWave(uint8_t output);
  void ConfigureBus(const BusDef& bus);
  void StopAdc();
  void StartAdc(const Config& config);
  std::array<std::array<uint16_t, kWaveSamples>, 2> wave_{};
  // Filled by DMA: scans of all inputs, in the order of the chip's numbers.
  static constexpr uint32_t kScans = 256;
  std::array<uint16_t, kScans * (kMaxAdc + 1)> scan_{};
  std::array<uint8_t, kMaxAdc> scan_at_{};  // by slot
  uint32_t scan_size_ = 0;                  // 0: off
  uint32_t scan_ref_at_ = 0;
  uint32_t scan_next_ = 0;
  uint32_t scan_next_us_ = 0;
  float ref_code_ = 0;
  float full_volts_ = 3.3f;
};

}  // namespace fixa
