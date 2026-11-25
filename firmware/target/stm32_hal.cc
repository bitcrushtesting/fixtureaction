#include "stm32_hal.h"

#include <algorithm>
#include <cstring>

#include "clock.h"
#include "json_reader.h"

namespace fixa {
namespace {

TIM_TypeDef* const kFreqTimer[4] = {TIM2, TIM3, TIM16, TIM17};
TIM_TypeDef* const kWaveTimer[2] = {TIM6, TIM7};
DMA_Channel_TypeDef* const kWaveDma[2] = {DMA1_Channel1, DMA1_Channel2};
volatile uint32_t* const kDacData[2] = {&DAC1->DHR12R1, &DAC1->DHR12R2};

// Output compare modes of channel 1, shifted by 8 for channel 2.
constexpr uint32_t kForceLow = 4u << TIM_CCMR1_OC1M_Pos;
constexpr uint32_t kToggle = 3u << TIM_CCMR1_OC1M_Pos;
constexpr uint32_t kPwm1 = 6u << TIM_CCMR1_OC1M_Pos;
constexpr uint32_t kPwm2 = 7u << TIM_CCMR1_OC1M_Pos;

volatile uint32_t pulses_left[4];

enum class Mode : uint32_t { kInput = 0, kOutput = 1, kAlternate = 2, kAnalog = 3 };

GPIO_TypeDef* Port(Pin pin) {
  GPIO_TypeDef* const ports[] = {GPIOA, GPIOB, GPIOC, GPIOD};
  return ports[pin / 16];
}

uint32_t Bit(Pin pin) { return 1u << (pin % 16); }

void Set(Pin pin, bool high) { Port(pin)->BSRR = high ? Bit(pin) : Bit(pin) << 16; }

void SetMode(Pin pin, Mode mode) {
  const int shift = 2 * (pin % 16);
  GPIO_TypeDef* port = Port(pin);
  port->MODER = (port->MODER & ~(3u << shift)) | (static_cast<uint32_t>(mode) << shift);
}

// Back to the reset state: analog, no pull, push-pull, slow.
void Release(Pin pin) {
  SetMode(pin, Mode::kAnalog);
  GPIO_TypeDef* port = Port(pin);
  port->OTYPER = port->OTYPER & ~Bit(pin);
  port->PUPDR = port->PUPDR & ~(3u << (2 * (pin % 16)));
  port->OSPEEDR = port->OSPEEDR & ~(3u << (2 * (pin % 16)));
}

void SetAlternate(Pin pin, uint32_t af) {
  const int n = pin % 16;
  const int shift = 4 * (n % 8);
  GPIO_TypeDef* port = Port(pin);
  port->AFR[n / 8] = (port->AFR[n / 8] & ~(0xFu << shift)) | (af << shift);
  // Medium speed: clean edges at 1 MHz without ringing on fixture wiring.
  port->OSPEEDR = (port->OSPEEDR & ~(3u << (2 * n))) | (1u << (2 * n));
  SetMode(pin, Mode::kAlternate);
}

constexpr uint32_t kDmamuxDac1 = 8;
constexpr uint32_t kDmamuxDac2 = 9;
constexpr uint32_t kDacTriggerTim6 = 5;
constexpr uint32_t kDacTriggerTim7 = 6;

bool has_channel2 = false;  // TIM3 has a quadrature B pin

I2C_TypeDef* I2c(const BusDef& bus) { return bus.index == 0 ? I2C1 : I2C2; }
SPI_TypeDef* Spi(const BusDef& bus) { return bus.index == 0 ? SPI1 : SPI2; }

void DelayUs(uint32_t us) {
  // 64 cycles; a round is about 4.
  volatile uint32_t i = us * 8;
  while (i > 0) {
    i = i - 1;
  }
}

// Frees a device that holds SDA low in the middle of a byte.
void I2cRecover(const BusDef& bus) {
  I2C_TypeDef* i2c = I2c(bus);
  i2c->CR1 = 0;
  if (!(Port(bus.data)->IDR & Bit(bus.data))) {
    // Open drain, both released.
    Set(bus.clock, true);
    Set(bus.data, true);
    SetMode(bus.clock, Mode::kOutput);
    SetMode(bus.data, Mode::kOutput);
    for (int i = 0; i < 9; ++i) {
      Set(bus.clock, false);
      DelayUs(5);
      Set(bus.clock, true);
      DelayUs(5);
    }
    // A stop condition.
    Set(bus.clock, false);
    Set(bus.data, false);
    DelayUs(5);
    Set(bus.clock, true);
    DelayUs(5);
    Set(bus.data, true);
    SetMode(bus.clock, Mode::kAlternate);
    SetMode(bus.data, Mode::kAlternate);
  }
  i2c->CR1 = I2C_CR1_PE;
}

// The last 8 KB of flash, in bank 2: the program in bank 1 keeps running while
// they are erased. Laid out as magic, length, CRC, 0, text.
constexpr uint32_t kStoreAddress = 0x0807E000;
constexpr uint32_t kStoreFirstPage = 124;  // within the bank
constexpr uint32_t kStorePages = 4;
constexpr uint32_t kStoreMagic = 0x46584131;
constexpr uint32_t kStoreHeader = 16;
static_assert(kStoreHeader + kMaxConfig + 8 <= kStorePages * 2048);

void FlashWait() {
  while (FLASH->SR & (FLASH_SR_BSY1 | FLASH_SR_BSY2 | FLASH_SR_CFGBSY)) {
  }
}

bool FlashOk() {
  FlashWait();
  // All error flags: bits 1 and 3 to 9, 14 and 15.
  const bool ok = (FLASH->SR & 0xC3FA) == 0;
  FLASH->SR = 0xC3FB;
  return ok;
}

bool FlashWrite(uint32_t address, uint32_t low, uint32_t high) {
  FLASH->CR = FLASH->CR | FLASH_CR_PG;
  *reinterpret_cast<volatile uint32_t*>(address) = low;
  __ISB();
  *reinterpret_cast<volatile uint32_t*>(address + 4) = high;
  const bool ok = FlashOk();
  FLASH->CR = FLASH->CR & ~FLASH_CR_PG;
  return ok;
}

bool HasChannel2(uint8_t index) { return index == 1 && has_channel2; }

void CountPulse(int index) {
  TIM_TypeDef* t = kFreqTimer[index];
  if (!(t->SR & TIM_SR_UIF)) return;
  t->SR = ~TIM_SR_UIF;
  const uint32_t left = pulses_left[index];
  if (left == 0) return;
  pulses_left[index] = left - 1;
  if (left == 2) t->CR1 = t->CR1 | TIM_CR1_OPM;  // the hardware stops after the next one
  if (left == 1) t->DIER = 0;
}

}  // namespace

extern "C" void TIM2_IRQHandler() { CountPulse(0); }
extern "C" void TIM3_TIM4_IRQHandler() { CountPulse(1); }
extern "C" void TIM16_FDCAN_IT0_IRQHandler() { CountPulse(2); }
extern "C" void TIM17_FDCAN_IT1_IRQHandler() { CountPulse(3); }

// Power failed while the configuration was written: reading it raises an NMI
// for the ECC error. The CRC then rejects the data.
extern "C" void NMI_Handler() {
  if (FLASH->ECCR & FLASH_ECCR_ECCD) FLASH->ECCR = FLASH->ECCR | FLASH_ECCR_ECCD;
  if (FLASH->ECC2R & FLASH_ECC2R_ECCD) FLASH->ECC2R = FLASH->ECC2R | FLASH_ECC2R_ECCD;
}

void Stm32Hal::Init() {
  RCC->IOPENR = RCC->IOPENR | RCC_IOPENR_GPIOAEN | RCC_IOPENR_GPIOBEN | RCC_IOPENR_GPIOCEN |
                RCC_IOPENR_GPIODEN;
  RCC->AHBENR = RCC->AHBENR | RCC_AHBENR_DMA1EN;
  RCC->APBENR1 = RCC->APBENR1 | RCC_APBENR1_TIM2EN | RCC_APBENR1_TIM3EN | RCC_APBENR1_TIM6EN |
                 RCC_APBENR1_TIM7EN | RCC_APBENR1_DAC1EN | RCC_APBENR1_I2C1EN |
                 RCC_APBENR1_I2C2EN | RCC_APBENR1_SPI2EN;
  RCC->APBENR2 = RCC->APBENR2 | RCC_APBENR2_SYSCFGEN | RCC_APBENR2_TIM1EN |
                 RCC_APBENR2_TIM16EN | RCC_APBENR2_TIM17EN | RCC_APBENR2_SPI1EN;
  (void)RCC->APBENR2;

  // Releases the USB-C dead battery pull-downs on PA8, PB15, PD0 and PD2.
  SYSCFG->CFGR1 = SYSCFG->CFGR1 | SYSCFG_CFGR1_UCPD1_STROBE | SYSCFG_CFGR1_UCPD2_STROBE;

  DMAMUX1_Channel0->CCR = kDmamuxDac1;
  DMAMUX1_Channel1->CCR = kDmamuxDac2;
  for (TIM_TypeDef* t : kWaveTimer) t->CR2 = 2u << TIM_CR2_MMS_Pos;  // trigger on update

  // PWM analog outputs: 4095 counts, so code 4095 is always high.
  TIM1->ARR = 4094;
  TIM1->CCMR1 = kPwm1 | TIM_CCMR1_OC1PE | (kPwm1 << 8) | TIM_CCMR1_OC2PE;
  TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E;
  TIM1->BDTR = TIM_BDTR_MOE;
  TIM1->EGR = TIM_EGR_UG;
  TIM1->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;

  for (uint8_t i = 2; i < 4; ++i) kFreqTimer[i]->BDTR = TIM_BDTR_MOE;
  for (const IRQn_Type irq :
       {TIM2_IRQn, TIM3_TIM4_IRQn, TIM16_FDCAN_IT0_IRQn, TIM17_FDCAN_IT1_IRQn}) {
    NVIC_SetPriority(irq, 0);
    NVIC_EnableIRQ(irq);
  }
}

uint32_t Stm32Hal::NowMs() { return Millis(); }

void Stm32Hal::Configure(const Config& config) {
  // Everything off and released. Not touched: ST-LINK serial port, USB, SWD,
  // and the pins that cannot be configured.
  I2C1->CR1 = 0;
  I2C2->CR1 = 0;
  SPI1->CR1 = 0;
  SPI2->CR1 = 0;
  StopWave(0);
  StopWave(1);
  TIM1->CCR1 = 0;
  TIM1->CCR2 = 0;
  for (Pin pin = 0; pin < 64; ++pin) {
    const bool fixed = pin == 2 || pin == 3 || (pin >= 11 && pin <= 14) || (pin >= 32 + 13 && pin < 48);
    if (!fixed) Release(pin);
  }
  DAC1->CR = 0;
  has_channel2 = false;

  for (const ChannelDef& c : config.channels)
    if (c.kind == Kind::kFreq && c.pin_b != kNoPin) has_channel2 = true;
  for (uint8_t i = 0; i < 4; ++i) FreqStop(i);

  for (const ChannelDef& c : config.channels) {
    switch (c.kind) {
      case Kind::kDigital:
        if (c.open_drain) Port(c.pin)->OTYPER = Port(c.pin)->OTYPER | Bit(c.pin);
        SetMode(c.pin, Mode::kInput);
        break;
      case Kind::kRelay:
        // The level first, then the output.
        RelayWrite(c, false);
        SetMode(c.pin, Mode::kOutput);
        break;
      case Kind::kAnalog:
      case Kind::kThermocouple:
        if (c.out.device >= 0) break;
        AnalogWrite(c.out.output, 0);
        if (c.out.output == 0) {
          DAC1->CR = DAC1->CR | (kDacTriggerTim6 << DAC_CR_TSEL1_Pos) | DAC_CR_EN1;
        } else if (c.out.output == 1) {
          DAC1->CR = DAC1->CR | (kDacTriggerTim7 << DAC_CR_TSEL2_Pos) | DAC_CR_EN2;
        } else {
          SetAlternate(c.pin, 2);  // TIM1
        }
        break;
      case Kind::kFreq:
        SetAlternate(c.pin, c.timer == 1 ? 1 : 2);
        if (c.pin_b != kNoPin) SetAlternate(c.pin_b, 1);
        break;
    }
  }
  // Chip selects before the clocks.
  for (const DeviceDef& d : config.devices) {
    if (d.cs == kNoPin) continue;
    Set(d.cs, true);
    SetMode(d.cs, Mode::kOutput);
  }
  for (const BusDef& bus : config.buses) ConfigureBus(bus);
}

void Stm32Hal::ConfigureBus(const BusDef& bus) {
  if (bus.spi) {
    SetAlternate(bus.clock, 0);
    SetAlternate(bus.data, 0);
    SPI_TypeDef* spi = Spi(bus);
    uint32_t divider = 0;  // 64 MHz / 2
    while (divider < 7 && (64'000'000u >> (divider + 1)) > bus.hz) ++divider;
    spi->CR2 = (7u << SPI_CR2_DS_Pos) | SPI_CR2_FRXTH;  // 8 bit
    spi->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | (divider << SPI_CR1_BR_Pos);
    spi->CR1 = spi->CR1 | SPI_CR1_SPE;
    return;
  }
  for (const Pin pin : {bus.clock, bus.data}) {
    GPIO_TypeDef* port = Port(pin);
    port->OTYPER = port->OTYPER | Bit(pin);
    // The weak pull-up only keeps a bus without resistors from floating.
    port->PUPDR = port->PUPDR | (1u << (2 * (pin % 16)));
    SetAlternate(pin, 6);
  }
  // The values of the reference manual for 8 and 4 MHz after the prescaler.
  I2c(bus)->TIMINGR = bus.hz == 400'000 ? 0x70320309 : 0xF0420F13;
  I2cRecover(bus);
}

void Stm32Hal::DigitalWrite(const ChannelDef& c, Level level) {
  if (level == Level::kHighZ) {
    SetMode(c.pin, Mode::kInput);
    return;
  }
  Set(c.pin, level == Level::kHigh);
  SetMode(c.pin, Mode::kOutput);
}

bool Stm32Hal::DigitalRead(const ChannelDef& c) { return (Port(c.pin)->IDR & Bit(c.pin)) != 0; }

void Stm32Hal::RelayWrite(const ChannelDef& c, bool closed) { Set(c.pin, closed != c.active_low); }

bool Stm32Hal::I2cWrite(const BusDef& bus, uint8_t address, std::span<const uint8_t> data) {
  I2C_TypeDef* i2c = I2c(bus);
  const uint32_t start = Millis();
  auto in_time = [&] { return Millis() - start <= 2; };
  i2c->ICR = I2C_ICR_NACKCF | I2C_ICR_STOPCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
  while ((i2c->ISR & I2C_ISR_BUSY) && in_time()) {
  }
  i2c->CR2 = (static_cast<uint32_t>(address) << 1) | (data.size() << I2C_CR2_NBYTES_Pos) |
             I2C_CR2_AUTOEND | I2C_CR2_START;
  size_t sent = 0;
  constexpr uint32_t kErrors = I2C_ISR_NACKF | I2C_ISR_BERR | I2C_ISR_ARLO;
  while (in_time()) {
    const uint32_t isr = i2c->ISR;
    if (isr & I2C_ISR_STOPF) {
      const bool ok = !(isr & kErrors) && sent == data.size();
      i2c->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF | I2C_ICR_BERRCF | I2C_ICR_ARLOCF;
      if (!ok) i2c->ISR = I2C_ISR_TXE;  // drop what was not sent
      return ok;
    }
    if (isr & (I2C_ISR_BERR | I2C_ISR_ARLO)) break;
    if ((isr & I2C_ISR_TXIS) && sent < data.size()) i2c->TXDR = data[sent++];
  }
  I2cRecover(bus);
  return false;
}

void Stm32Hal::SpiWrite(const BusDef& bus, Pin cs, std::span<const uint8_t> data) {
  SPI_TypeDef* spi = Spi(bus);
  Set(cs, false);
  for (const uint8_t byte : data) {
    while (!(spi->SR & SPI_SR_TXE)) {
    }
    *reinterpret_cast<volatile uint8_t*>(&spi->DR) = byte;
  }
  while (spi->SR & (SPI_SR_FTLVL | SPI_SR_BSY)) {
  }
  Set(cs, true);
}

bool Stm32Hal::StoreConfig(std::string_view text) {
  if (text.size() > kMaxConfig) return false;
  FlashWait();
  if (FLASH->CR & FLASH_CR_LOCK) {
    FLASH->KEYR = 0x45670123;
    FLASH->KEYR = 0xCDEF89AB;
  }
  FLASH->SR = 0xC3FB;
  bool ok = true;
  for (uint32_t page = kStoreFirstPage; ok && page < kStoreFirstPage + kStorePages; ++page) {
    IWDG->KR = 0xAAAA;
    const uint32_t cr = FLASH_CR_PER | FLASH_CR_BKER | (page << FLASH_CR_PNB_Pos);
    FLASH->CR = cr;
    FLASH->CR = cr | FLASH_CR_STRT;
    ok = FlashOk();
  }
  FLASH->CR = 0;
  if (!text.empty()) {
    for (size_t i = 0; ok && i < text.size(); i += 8) {
      uint32_t words[2] = {0, 0};
      std::memcpy(words, text.data() + i, std::min<size_t>(8, text.size() - i));
      ok = FlashWrite(kStoreAddress + kStoreHeader + i, words[0], words[1]);
    }
    // The header last: without it, the rest does not count.
    ok = ok && FlashWrite(kStoreAddress + 8, Crc32(text), 0);
    ok = ok && FlashWrite(kStoreAddress, kStoreMagic, text.size());
  }
  FLASH->CR = FLASH_CR_LOCK;
  // The instruction cache also serves data reads.
  FLASH->ACR = FLASH->ACR & ~FLASH_ACR_ICEN;
  FLASH->ACR = FLASH->ACR | FLASH_ACR_ICRST;
  FLASH->ACR = FLASH->ACR & ~FLASH_ACR_ICRST;
  FLASH->ACR = FLASH->ACR | FLASH_ACR_ICEN;
  return ok && StoredConfig() == text;
}

std::string Stm32Hal::StoredConfig() {
  const auto* header = reinterpret_cast<const volatile uint32_t*>(kStoreAddress);
  const uint32_t magic = header[0];
  const uint32_t size = header[1];
  const uint32_t crc = header[2];
  if (magic != kStoreMagic || size > kMaxConfig) return {};
  std::string text(reinterpret_cast<const char*>(kStoreAddress + kStoreHeader), size);
  return Crc32(text) == crc ? text : std::string();
}

void Stm32Hal::StopWave(uint8_t index) {
  kWaveTimer[index]->CR1 = 0;
  const int shift = 16 * index;
  DAC1->CR = DAC1->CR & ~((DAC_CR_TEN1 | DAC_CR_DMAEN1) << shift);
  kWaveDma[index]->CCR = 0;
  DAC1->SR = DAC_SR_DMAUDR1 << shift;
}

void Stm32Hal::AnalogWrite(uint8_t index, uint16_t code) {
  if (index >= 2) {
    (index == 2 ? TIM1->CCR1 : TIM1->CCR2) = code;
    return;
  }
  StopWave(index);
  *kDacData[index] = code;
}

void Stm32Hal::AnalogWave(uint8_t index, std::span<const uint16_t> codes,
                          const TimerSetting& clock) {
  StopWave(index);
  std::copy(codes.begin(), codes.end(), wave_[index].begin());
  DMA_Channel_TypeDef* dma = kWaveDma[index];
  dma->CPAR = reinterpret_cast<uint32_t>(kDacData[index]);
  dma->CMAR = reinterpret_cast<uint32_t>(wave_[index].data());
  dma->CNDTR = codes.size();
  // 16 bit memory to 32 bit register, circular.
  dma->CCR = DMA_CCR_MSIZE_0 | DMA_CCR_PSIZE_1 | DMA_CCR_MINC | DMA_CCR_CIRC | DMA_CCR_DIR |
             DMA_CCR_EN;
  DAC1->CR = DAC1->CR | ((DAC_CR_TEN1 | DAC_CR_DMAEN1) << (16 * index));
  TIM_TypeDef* t = kWaveTimer[index];
  t->PSC = clock.prescaler;
  t->ARR = clock.period - 1;
  t->EGR = TIM_EGR_UG;
  t->CR1 = TIM_CR1_CEN;
}

void Stm32Hal::FreqStop(uint8_t index) {
  TIM_TypeDef* t = kFreqTimer[index];
  t->DIER = 0;
  t->CR1 = TIM_CR1_URS;
  t->CCMR1 = kForceLow | (HasChannel2(index) ? kForceLow << 8 : 0);
  // Also takes back the inverted polarity of a reversed encoder.
  t->CCER = TIM_CCER_CC1E | (HasChannel2(index) ? TIM_CCER_CC2E : 0);
  t->CNT = 0;
  t->SR = 0;
  pulses_left[index] = 0;
}

void Stm32Hal::FreqStart(uint8_t index, const TimerSetting& timer, uint32_t high,
                         uint32_t pulses) {
  FreqStop(index);
  TIM_TypeDef* t = kFreqTimer[index];
  t->PSC = timer.prescaler;
  t->ARR = timer.period - 1;
  // PWM mode 2: each period is low first, then high. So a counted train starts
  // and, stopped at count 0, ends low.
  t->CCR1 = timer.period - high;
  const uint32_t channel2 = HasChannel2(index) ? kForceLow << 8 : 0;
  // Through "frozen", so that the mode change evaluates the comparison.
  t->CCMR1 = TIM_CCMR1_OC1PE | channel2;
  t->EGR = TIM_EGR_UG;
  t->CCMR1 = kPwm2 | TIM_CCMR1_OC1PE | channel2;
  t->SR = 0;
  uint32_t cr1 = TIM_CR1_URS | TIM_CR1_ARPE | TIM_CR1_CEN;
  if (pulses > 0) {
    pulses_left[index] = pulses;
    t->DIER = TIM_DIER_UIE;
    if (pulses == 1) cr1 |= TIM_CR1_OPM;
  }
  t->CR1 = cr1;
}

void Stm32Hal::FreqRetune(uint8_t index, const TimerSetting& timer, uint32_t high) {
  TIM_TypeDef* t = kFreqTimer[index];
  // All three take effect at the same period boundary.
  t->CR1 = t->CR1 | TIM_CR1_UDIS;
  t->PSC = timer.prescaler;
  t->ARR = timer.period - 1;
  t->CCR1 = timer.period - high;
  t->CR1 = t->CR1 & ~TIM_CR1_UDIS;
}

void Stm32Hal::FreqQuadrature(uint8_t index, const TimerSetting& timer, bool reverse) {
  FreqStop(index);
  TIM_TypeDef* t = kFreqTimer[index];
  t->PSC = timer.prescaler;
  t->ARR = timer.period - 1;
  // Both outputs toggle once per timer period, half a period apart: 90 degrees
  // of the signal. Not at count 0, where the first match would be ambiguous.
  t->CCR1 = timer.period / 4;
  t->CCR2 = timer.period / 4 + timer.period / 2;
  t->EGR = TIM_EGR_UG;
  t->SR = 0;
  t->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E | (reverse ? TIM_CCER_CC2P : 0);
  t->CCMR1 = kToggle | (kToggle << 8);
  t->CR1 = TIM_CR1_URS | TIM_CR1_ARPE | TIM_CR1_CEN;
}

bool Stm32Hal::FreqPulsesDone(uint8_t index) { return pulses_left[index] == 0; }

}  // namespace fixa
