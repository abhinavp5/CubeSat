#include "DebugUart.h"
#include "peripheral_map.h"
#include "stm32g4xx_hal.h"

namespace {
constexpr uint32_t BAUD = 115200;
}

bool debug_uart_init() {
  if (!claim_pin(PA2)) {
    return false;
  }
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_LPUART1_CLK_ENABLE(); // kernel clock resets to PCLK1

  GPIO_InitTypeDef gpio{};
  gpio.Pin = GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &gpio);

  // ponytail: TX-only, blocking, register-level; move to HAL_UART + DMA if
  // printing ever slows a task down
  // LPUART divides by BRR/256, unlike a normal USART
  LPUART1->BRR = static_cast<uint32_t>(
      (256ULL * HAL_RCC_GetPCLK1Freq() + BAUD / 2) / BAUD);
  LPUART1->CR1 = USART_CR1_TE | USART_CR1_UE;
  return true;
}

// syscalls.c sends every printf byte here. Without this definition its weak
// declaration resolves to address 0 and printf jumps there and crashes.
extern "C" int __io_putchar(int ch) {
  if (ch == '\n') {
    __io_putchar('\r'); // terminals expect \r\n
  }
  while (!(LPUART1->ISR & USART_ISR_TXE_TXFNF)) {
  }
  LPUART1->TDR = static_cast<uint8_t>(ch);
  return ch;
}
