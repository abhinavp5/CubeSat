#ifndef SPI_DRIVER_H
#define SPI_DRIVER_H

#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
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
  bool _validate_spi_pin();
  static constexpr uint32_t timeoutMS = 25;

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

  bool write(uint8_t *tx_data, uint16_t data_len);
  bool read(uint8_t *tx_data, uint8_t *rx_data, uint16_t data_len);
};

#endif /* SPI_DRIVER_H */
