#include "stm32f4xx_hal.h"
#include "adcs_frame.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define FRAME_LEN ADCS_FRAME_LEN
#define STALE_MS 250u
#define SERIAL_RING_LEN 256u

static UART_HandleTypeDef uart;
static SPI_HandleTypeDef spi;
static DMA_HandleTypeDef spi_rx_dma;
static DMA_HandleTypeDef spi_tx_dma;

static uint8_t uart_byte;
static volatile uint16_t serial_head;
static volatile uint16_t serial_tail;
static volatile uint8_t serial_overflow;
static uint8_t serial_ring[SERIAL_RING_LEN];

static AdcsFrameParser parser;
static uint8_t latest[FRAME_LEN];
static uint8_t spi_tx[FRAME_LEN];
static uint8_t spi_rx[FRAME_LEN];
static uint32_t last_valid_ms;
static uint32_t last_report_ms;
static bool have_valid;
static bool spi_dirty;
static volatile uint8_t cs_risen;
static volatile uint8_t spi_error;

static void fatal(void) {
  __disable_irq();
  for (;;) {}
}

static void consume_serial_byte(uint8_t byte) {
  if (adcs_parser_push(&parser, byte, latest)) {
    last_valid_ms = HAL_GetTick();
    have_valid = true;
    spi_dirty = true;
  }
}

static void configure_uart(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_USART2_CLK_ENABLE();
  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(GPIOA, &gpio);

  uart.Instance = USART2;
  uart.Init.BaudRate = 115200;
  uart.Init.WordLength = UART_WORDLENGTH_8B;
  uart.Init.StopBits = UART_STOPBITS_1;
  uart.Init.Parity = UART_PARITY_NONE;
  uart.Init.Mode = UART_MODE_TX_RX;
  uart.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  uart.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&uart) != HAL_OK) fatal();
  HAL_NVIC_SetPriority(USART2_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(USART2_IRQn);
  if (HAL_UART_Receive_IT(&uart, &uart_byte, 1) != HAL_OK) fatal();
}

static void configure_spi(void) {
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_SPI1_CLK_ENABLE();
  __HAL_RCC_DMA2_CLK_ENABLE();
  __HAL_RCC_SYSCFG_CLK_ENABLE();

  GPIO_InitTypeDef gpio = {0};
  gpio.Pin = GPIO_PIN_4 | GPIO_PIN_5 | GPIO_PIN_6 | GPIO_PIN_7;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  gpio.Alternate = GPIO_AF5_SPI1;
  HAL_GPIO_Init(GPIOA, &gpio);

  // Observe the same NSS pin on its rising edge to recover partial transfers.
  SYSCFG->EXTICR[1] &= ~0xfu;
  EXTI->IMR |= GPIO_PIN_4;
  EXTI->RTSR |= GPIO_PIN_4;
  EXTI->FTSR &= ~GPIO_PIN_4;
  EXTI->PR = GPIO_PIN_4;
  HAL_NVIC_SetPriority(EXTI4_IRQn, 2, 0);
  HAL_NVIC_EnableIRQ(EXTI4_IRQn);

  spi_rx_dma.Instance = DMA2_Stream0;
  spi_rx_dma.Init.Channel = DMA_CHANNEL_3;
  spi_rx_dma.Init.Direction = DMA_PERIPH_TO_MEMORY;
  spi_rx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
  spi_rx_dma.Init.MemInc = DMA_MINC_ENABLE;
  spi_rx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  spi_rx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  spi_rx_dma.Init.Mode = DMA_NORMAL;
  spi_rx_dma.Init.Priority = DMA_PRIORITY_HIGH;
  spi_rx_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&spi_rx_dma) != HAL_OK) fatal();

  spi_tx_dma.Instance = DMA2_Stream3;
  spi_tx_dma.Init.Channel = DMA_CHANNEL_3;
  spi_tx_dma.Init.Direction = DMA_MEMORY_TO_PERIPH;
  spi_tx_dma.Init.PeriphInc = DMA_PINC_DISABLE;
  spi_tx_dma.Init.MemInc = DMA_MINC_ENABLE;
  spi_tx_dma.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
  spi_tx_dma.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
  spi_tx_dma.Init.Mode = DMA_NORMAL;
  spi_tx_dma.Init.Priority = DMA_PRIORITY_HIGH;
  spi_tx_dma.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  if (HAL_DMA_Init(&spi_tx_dma) != HAL_OK) fatal();

  spi.Instance = SPI1;
  spi.Init.Mode = SPI_MODE_SLAVE;
  spi.Init.Direction = SPI_DIRECTION_2LINES;
  spi.Init.DataSize = SPI_DATASIZE_8BIT;
  spi.Init.CLKPolarity = SPI_POLARITY_LOW;
  spi.Init.CLKPhase = SPI_PHASE_1EDGE;
  spi.Init.NSS = SPI_NSS_HARD_INPUT;
  spi.Init.FirstBit = SPI_FIRSTBIT_MSB;
  spi.Init.TIMode = SPI_TIMODE_DISABLE;
  spi.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  if (HAL_SPI_Init(&spi) != HAL_OK) fatal();
  __HAL_LINKDMA(&spi, hdmarx, spi_rx_dma);
  __HAL_LINKDMA(&spi, hdmatx, spi_tx_dma);
  HAL_NVIC_SetPriority(DMA2_Stream0_IRQn, 1, 0);
  HAL_NVIC_SetPriority(DMA2_Stream3_IRQn, 1, 0);
  HAL_NVIC_EnableIRQ(DMA2_Stream0_IRQn);
  HAL_NVIC_EnableIRQ(DMA2_Stream3_IRQn);
}

// HAL_SPI_Abort times out as a slave: DMA preloads DR and no master clocks it
// out, so TXE never sets. A peripheral reset drops that byte.
static void reset_spi(void) {
  (void)HAL_DMA_Abort(&spi_tx_dma);
  (void)HAL_DMA_Abort(&spi_rx_dma);
  __HAL_RCC_SPI1_FORCE_RESET();
  __HAL_RCC_SPI1_RELEASE_RESET();
  if (HAL_SPI_Init(&spi) != HAL_OK) fatal();
}

static void arm_spi(void) {
  if (have_valid) {
    memcpy(spi_tx, latest, FRAME_LEN);
  } else {
    memset(spi_tx, 0, FRAME_LEN);
    spi_tx[0] = 0xa5;
    spi_tx[8] = 0x00; spi_tx[9] = 0x00;
    spi_tx[10] = 0x80; spi_tx[11] = 0x3f; // identity quaternion w = 1
  }
  const bool stale = !have_valid || (uint32_t)(HAL_GetTick() - last_valid_ms) > STALE_MS;
  spi_tx[36] = (uint8_t)((spi_tx[36] & ~1u) | (stale ? 1u : 0u));
  adcs_frame_set_crc(spi_tx);
  if (HAL_SPI_TransmitReceive_DMA(&spi, spi_tx, spi_rx, FRAME_LEN) != HAL_OK) fatal();
  spi_dirty = false;
}

// ponytail: 5 Hz raw echo of the SPI frame. Every frame is ~4 ms of UART and
// would make the slave miss the master's 10 ms poll.
static void report_frame(void) {
  (void)HAL_UART_Transmit(&uart, spi_tx, FRAME_LEN, 20);
}

int main(void) {
  HAL_Init(); // F446 reset clock is HSI 16 MHz; enough for UART and SPI slave DMA.
  configure_uart();
  configure_spi();
  arm_spi();

  for (;;) {
    if (serial_overflow) {
      serial_overflow = 0;
      parser.length = 0;
    }
    while (serial_tail != serial_head) {
      uint8_t byte = serial_ring[serial_tail];
      serial_tail = (uint16_t)((serial_tail + 1u) % SERIAL_RING_LEN);
      consume_serial_byte(byte);
    }
    const bool stale = !have_valid || (uint32_t)(HAL_GetTick() - last_valid_ms) > STALE_MS;
    if (stale != ((spi_tx[36] & 1u) != 0)) spi_dirty = true;
    if (HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET &&
        (cs_risen || spi_dirty || spi_error)) {
      cs_risen = 0;
      spi_error = 0;
      reset_spi();
      arm_spi();
    }
    if ((uint32_t)(HAL_GetTick() - last_report_ms) >= 200u &&
        HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_4) == GPIO_PIN_SET) {
      last_report_ms = HAL_GetTick();
      report_frame();
    }
  }
}

void SysTick_Handler(void) { HAL_IncTick(); }
void USART2_IRQHandler(void) { HAL_UART_IRQHandler(&uart); }
void DMA2_Stream0_IRQHandler(void) { HAL_DMA_IRQHandler(&spi_rx_dma); }
void DMA2_Stream3_IRQHandler(void) { HAL_DMA_IRQHandler(&spi_tx_dma); }
void EXTI4_IRQHandler(void) { HAL_GPIO_EXTI_IRQHandler(GPIO_PIN_4); }

void HAL_GPIO_EXTI_Callback(uint16_t pin) {
  if (pin == GPIO_PIN_4) cs_risen = 1;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *handle) {
  if (handle != &uart) return;
  const uint16_t next = (uint16_t)((serial_head + 1u) % SERIAL_RING_LEN);
  if (next == serial_tail) serial_overflow = 1;
  else {
    serial_ring[serial_head] = uart_byte;
    serial_head = next;
  }
  if (HAL_UART_Receive_IT(&uart, &uart_byte, 1) != HAL_OK) serial_overflow = 1;
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *handle) {
  if (handle == &uart) {
    serial_overflow = 1;
    HAL_UART_Receive_IT(&uart, &uart_byte, 1);
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *handle) {
  if (handle == &spi) spi_error = 1;
}
