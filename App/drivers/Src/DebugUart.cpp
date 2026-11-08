#include "DebugUart.h"
#include "UsbSerial.h"
#include "peripheral_map.h"
#include "queue.h"
#include "semphr.h"
#include "stm32g4xx_hal.h"
#include "task.h"
#include "test_config.h"
#include <cstdarg>
#include <cstdio>
#include <cstring>

extern "C" int __io_putchar(int ch);

namespace {
constexpr uint32_t BAUD = 115200;
constexpr UBaseType_t RX_QUEUE_LEN = 64;
QueueHandle_t rx_queue = nullptr;

// ADDED: one task prints at a time. The C library's printf is not safe when
// two tasks print at once (e.g. both gimbal axes saying "calibrated"): the
// text gets mixed and the board can crash.
SemaphoreHandle_t tx_mutex = nullptr;

bool tx_lock() {
  if (tx_mutex == nullptr ||
      xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
    return false; // before the scheduler starts only one thing runs anyway
  }
  xSemaphoreTake(tx_mutex, portMAX_DELAY);
  return true;
}

void tx_unlock(bool locked) {
  if (locked) {
    xSemaphoreGive(tx_mutex);
  }
}

// Every printf/puts/putchar byte goes through here
void write_out(const char *buf, int len) {
#if TEST_MODE == PCB
  // Send runs between newlines in one call; terminals expect \r\n
  int start = 0;
  for (int i = 0; i < len; ++i) {
    if (buf[i] == '\n') {
      usb_serial_write(buf + start, i - start);
      usb_serial_write("\r\n", 2);
      start = i + 1;
    }
  }
  usb_serial_write(buf + start, len - start);
#else
  for (int i = 0; i < len; ++i) {
    __io_putchar(buf[i]);
  }
#endif
}
} // namespace

bool debug_uart_init() {
#if TEST_MODE == PCB
  rx_queue = xQueueCreate(RX_QUEUE_LEN, sizeof(char));
  tx_mutex = xSemaphoreCreateMutex();
  return rx_queue != nullptr && usb_serial_init(rx_queue);
#endif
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
  tx_mutex = xSemaphoreCreateMutex(); // ADDED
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
#if TEST_MODE == PCB
  const char c = static_cast<char>(ch);
  write_out(&c, 1);
#else
  if (ch == '\n') {
    __io_putchar('\r'); // terminals expect \r\n
  }
  while (!(LPUART1->ISR & USART_ISR_TXE_TXFNF)) {
  }
  LPUART1->TDR = static_cast<uint8_t>(ch);
#endif
  return ch;
}

// ADDED: thread-safe printf, puts and putchar. These replace the C library
// versions, so every existing printf in the project goes through the lock
// with no other code changes. (The compiler turns some printf calls into
// puts or putchar, so those are replaced too.)
extern "C" int printf(const char *format, ...) {
  char buf[192]; // longest line printed is ~110 characters
  va_list args;
  va_start(args, format);
  const int n = vsnprintf(buf, sizeof buf, format, args);
  va_end(args);
  if (n < 0) {
    return n;
  }
  const int len = n < static_cast<int>(sizeof buf) ? n : sizeof buf - 1;
  const bool locked = tx_lock();
  write_out(buf, len);
  tx_unlock(locked);
  return n;
}

extern "C" int puts(const char *s) {
  const bool locked = tx_lock();
  write_out(s, static_cast<int>(strlen(s)));
  write_out("\n", 1);
  tx_unlock(locked);
  return 1;
}
extern "C" int putchar(int ch) {
  const char c = static_cast<char>(ch);
  const bool locked = tx_lock();
  write_out(&c, 1);
  tx_unlock(locked);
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