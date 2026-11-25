#include "clock.h"

#include "stm32g0xx.h"

namespace {
volatile uint32_t millis = 0;
}

extern "C" void SysTick_Handler() { millis = millis + 1; }

uint32_t Millis() { return millis; }

uint32_t Micros() {
  // Also right in an interrupt that keeps SysTick_Handler waiting.
  const uint32_t masked = __get_PRIMASK();
  __disable_irq();
  uint32_t ms = millis;
  uint32_t left = SysTick->VAL;
  if (SCB->ICSR & SCB_ICSR_PENDSTSET_Msk) {
    ++ms;
    left = SysTick->VAL;
  }
  __set_PRIMASK(masked);
  return ms * 1000 + (63'999 - left) / 64;
}

void ClockInit() {
  // Two wait states for 64 MHz in voltage range 1, the reset default.
  FLASH->ACR = (FLASH->ACR & ~FLASH_ACR_LATENCY) | FLASH_ACR_LATENCY_1 | FLASH_ACR_PRFTEN |
               FLASH_ACR_ICEN;
  while ((FLASH->ACR & FLASH_ACR_LATENCY) != FLASH_ACR_LATENCY_1) {
  }
  // HSI16 / 1 * 8 / 2 = 64 MHz
  RCC->CR &= ~RCC_CR_PLLON;
  while (RCC->CR & RCC_CR_PLLRDY) {
  }
  RCC->PLLCFGR = RCC_PLLCFGR_PLLSRC_HSI | (8u << RCC_PLLCFGR_PLLN_Pos) |
                 (1u << RCC_PLLCFGR_PLLR_Pos) | RCC_PLLCFGR_PLLREN;
  RCC->CR |= RCC_CR_PLLON;
  while (!(RCC->CR & RCC_CR_PLLRDY)) {
  }
  RCC->CFGR = (RCC->CFGR & ~RCC_CFGR_SW) | RCC_CFGR_SW_1;  // PLLRCLK
  while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_1) {
  }
  SystemCoreClockUpdate();
  SysTick_Config(64'000'000 / 1000);

  RCC->CR |= RCC_CR_HSI48ON;
  while (!(RCC->CR & RCC_CR_HSI48RDY)) {
  }
  RCC->CCIPR2 &= ~RCC_CCIPR2_USBSEL;  // HSI48
  RCC->APBENR1 = RCC->APBENR1 | RCC_APBENR1_CRSEN | RCC_APBENR1_PWREN | RCC_APBENR1_USBEN;
  // The reset value of CRS->CFGR already synchronises to the USB frames.
  CRS->CR = CRS->CR | CRS_CR_AUTOTRIMEN | CRS_CR_CEN;
  PWR->CR2 = PWR->CR2 | PWR_CR2_USV;
}
