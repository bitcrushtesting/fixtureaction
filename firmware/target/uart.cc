#include "uart.h"

#include <cstdint>

#include "stm32g0xx.h"

namespace {

// Single producer, single consumer; sizes are powers of two.
template <uint32_t kSize>
struct Ring {
  volatile uint32_t head = 0;
  volatile uint32_t tail = 0;
  volatile uint8_t data[kSize];
  bool Put(uint8_t c) {
    if (head - tail >= kSize) return false;
    data[head % kSize] = c;
    head = head + 1;
    return true;
  }
  int Get() {
    if (head == tail) return -1;
    const uint8_t c = data[tail % kSize];
    tail = tail + 1;
    return c;
  }
};

Ring<2048> rx;
Ring<1024> tx;

}  // namespace

extern "C" void USART2_LPUART2_IRQHandler() {
  const uint32_t isr = USART2->ISR;
  USART2->ICR = USART_ICR_ORECF | USART_ICR_NECF | USART_ICR_FECF | USART_ICR_PECF;
  if (isr & USART_ISR_RXNE_RXFNE) rx.Put(static_cast<uint8_t>(USART2->RDR));
  if ((USART2->CR1 & USART_CR1_TXEIE_TXFNFIE) && (isr & USART_ISR_TXE_TXFNF)) {
    const int c = tx.Get();
    if (c >= 0) {
      USART2->TDR = static_cast<uint32_t>(c);
    } else {
      USART2->CR1 = USART2->CR1 & ~USART_CR1_TXEIE_TXFNFIE;
    }
  }
}

void UartInit() {
  RCC->APBENR1 = RCC->APBENR1 | RCC_APBENR1_USART2EN;
  (void)RCC->APBENR1;
  // AF1 on PA2 and PA3; pull-up on RX for a board without its ST-LINK.
  GPIOA->AFR[0] = (GPIOA->AFR[0] & ~0xFF00u) | 0x1100u;
  GPIOA->PUPDR = (GPIOA->PUPDR & ~(3u << 6)) | (1u << 6);
  GPIOA->MODER = (GPIOA->MODER & ~0xF0u) | 0xA0u;
  USART2->BRR = (64'000'000 + 230'400 / 2) / 230'400;
  USART2->CR1 = USART_CR1_FIFOEN | USART_CR1_RXNEIE_RXFNEIE | USART_CR1_TE | USART_CR1_RE |
                USART_CR1_UE;
  NVIC_SetPriority(USART2_LPUART2_IRQn, 1);
  NVIC_EnableIRQ(USART2_LPUART2_IRQn);
}

int UartRead() { return rx.Get(); }

size_t UartWrite(const char* data, size_t size) {
  size_t sent = 0;
  while (sent < size && tx.Put(static_cast<uint8_t>(data[sent]))) ++sent;
  __disable_irq();
  USART2->CR1 = USART2->CR1 | USART_CR1_TXEIE_TXFNFIE;
  __enable_irq();
  return sent;
}
