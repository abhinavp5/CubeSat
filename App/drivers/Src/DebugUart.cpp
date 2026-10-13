#include "DebugUart.h"
#include "peripheral_map.h"
#include "queue.h"
#include "stm32g4xx_hal.h"

namespace {
constexpr uint32_t BAUD = 115200;
constexpr UBaseType_t RX_QUEUE_LEN = 64;
QueueHandle_t rx_queue = nullptr;
} // namespace

bool debug_uart_init() {
  if (!claim_pin(PA2)) {
    return false;
  }
  const bool rx_pin = claim_pin(PA3);
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_LPUART1_CLK_ENABLE(); // kernel clock resets to PCLK1

  GPIO_InitTypeDef gpio{};
  gpio.Pin = rx_pin ? (GPIO_PIN_2 | GPIO_PIN_3) : GPIO_PIN_2;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP; // idle-high line; harmless on TX
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  gpio.Alternate = GPIO_AF12_LPUART1;
  HAL_GPIO_Init(GPIOA, &gpio);

  // ponytail: TX blocking and register-level; move to HAL_UART + DMA if
  // printing ever slows a task down
  // LPUART divides by BRR/256, unlike a normal USART
  LPUART1->BRR = static_cast<uint32_t>(
      (256ULL * HAL_RCC_GetPCLK1Freq() + BAUD / 2) / BAUD);

  uint32_t cr1 = USART_CR1_TE | USART_CR1_UE;
  if (rx_pin) {
    rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(char));
    if (rx_queue != nullptr) {
      cr1 |= USART_CR1_RE | USART_CR1_RXNEIE_RXFNEIE; // receive + interrupt
      // Must not be more urgent than FreeRTOS allows for FromISR calls
      HAL_NVIC_SetPriority(LPUART1_IRQn,
                           configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
      HAL_NVIC_EnableIRQ(LPUART1_IRQn);
    }
  }
  LPUART1->CR1 = cr1;
  return true;
}

bool debug_uart_getc(char &c, TickType_t timeout) {
  if (rx_queue == nullptr) {
    vTaskDelay(timeout); // no receiver: behave like a timeout
    return false;
  }
  return xQueueReceive(rx_queue, &c, timeout) == pdTRUE;
}

extern "C" void LPUART1_IRQHandler(void) {
  const uint32_t isr = LPUART1->ISR;
  if (isr & USART_ISR_ORE) {
    LPUART1->ICR = USART_ICR_ORECF; // overrun: clear it or RX stops
  }
  BaseType_t woken = pdFALSE;
  if (isr & USART_ISR_RXNE_RXFNE) {
    const char c = static_cast<char>(LPUART1->RDR & 0xFF); // clears RXNE
    if (rx_queue != nullptr) {
      xQueueSendFromISR(rx_queue, &c, &woken); // dropped if the queue is full
    }
  }
  portYIELD_FROM_ISR(woken);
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


/*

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

*/
