#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include "FreeRTOS.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include "task.h"
#include <array>
#include <atomic>
#include <bitset>
#include <stdint.h>

class SPI {
private:
  bool initialized_ = false; // pins valid and peripheral claimed
  bool hw_ready_ = false;    // init() configured clocks, pins and SPI
  spi_peripheral peripheral_{};
  uint8_t miso_af_ = 0;
  uint8_t mosi_af_ = 0;
  uint8_t sclk_af_ = 0;
  SPI_HandleTypeDef *hal_ = nullptr; // hspiN from the imported spi.c
  inline static std::bitset<SPI_INSTANCE_LEN> occupied_map_;
  Pin miso_;
  Pin mosi_;
  Pin sclk_;
  Pin cs_;
  bool pulse_cs_per_byte_ = false;
  uint8_t index_ = 0;
  uint8_t nss_af_ = 0;
  bool slave_ = false;
  uint8_t *slave_rx_ = nullptr;
  uint8_t *slave_latest_ = nullptr;
  uint16_t slave_len_ = 0;
  std::atomic<bool> slave_ready_{false};
  std::atomic<uint16_t> slave_errors_{0};
  DMA_HandleTypeDef
      hdma_rx_{}; // slave_transfer() DMA, DMA2 (see SpiDriver.cpp)
  DMA_HandleTypeDef hdma_tx_{};
  TaskHandle_t volatile waiter_ = nullptr; // task blocked in slave_transfer()
  inline static std::array<SPI *, SPI_INSTANCE_LEN> registry_{};
  bool _validate_spi_pin();
  bool _setup_slave();
  bool _arm_slave();
  bool _cs_low();
  static constexpr uint32_t timeoutMS = 250;

public:
  // spi_prescaler_from_baud() in the imported spi.c assumes a 16 MHz
  // peripheral clock (HSI, no APB divider); init() refuses to run if
  // PCLK1/PCLK2 are not 16 MHz.
  static constexpr uint32_t BAUD_CLOCK_HZ = 16000000;

  // Only validates and claims the pins; touches no hardware, so it is safe to
  // construct before HAL_Init()/SystemClock_Config().
  // CS is an active-low GPIO. Some slaves, including the Pi BSC, need a
  // separate CS pulse for every byte rather than one for the whole buffer.
  SPI(Pin MISO, Pin MOSI, Pin SCLK, Pin CS, bool pulse_cs_per_byte = false);

  // Enables clocks, configures the pins and the SPI peripheral as master.
  // Call once after SystemClock_Config().
  bool init(uint32_t baudrate = 1000000);

  // Slave mode over DMA. Each chip-select frame is one slave_transfer(): it
  // waits for CS high before arming, and fails if the frame ends short or
  // `timeout` ticks pass (portMAX_DELAY waits forever). Any failure calls
  // slave_reset(), so the next call starts clean on the next CS frame.
  bool listen();
  bool slave_transfer(uint8_t *tx, uint8_t *rx, uint16_t len,
                      TickType_t timeout);
  // Drops whatever is in flight and empties both FIFOs. Call it after a frame
  // whose contents were wrong (it may have been longer than len).
  void slave_reset();

  // Slave mode, fixed-length DMA receive. take() copies the last frame.
  bool listen(uint8_t *rx, uint8_t *latest, uint16_t len);
  bool take(uint8_t *dst);
  uint16_t take_errors();
  void recover(); // re-arms after a frame that ended short
  void resync();  // call after a frame with bad contents: drops stray bytes

  bool write(uint8_t *tx_data, uint16_t data_len);
  bool read(uint8_t *tx_data, uint8_t *rx_data, uint16_t data_len);

  static SPI *from_hal(SPI_HandleTypeDef *hspi);
  static void irq(uint8_t idx);
  static void irq_dma(uint8_t idx, bool tx);
  void isr_rx();
  void isr_txrx_done();
  void isr_error();
};

#endif /* SPI_DRIVER_H */
