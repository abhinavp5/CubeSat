#include "SpiDriver.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"

// Imported CubeMX code, Platform/STM32G474VET3/Src/spi.c
extern "C" {
SPI_HandleTypeDef *SPI_init(SPI_TypeDef *inst, uint32_t baudrate);
void HAL_SPI_MspInit_custom(SPI_TypeDef *inst, Pin pin, uint8_t af);
}

SPI::SPI(Pin MISO, Pin MOSI, Pin SCLK) : miso_{MISO}, mosi_{MOSI}, sclk_{SCLK} {
  if (_validate_spi_pin()) {
    initialized_ = true;
  }
}

bool SPI::init(uint32_t baudrate) {
  if (!initialized_) {
    return false; // invalid pins or peripheral already claimed
  }
  if (hw_ready_) {
    return true;
  }
  // The imported spi.c picks a prescaler from a 16 MHz kernel clock.
  if (HAL_RCC_GetPCLK1Freq() != BAUD_CLOCK_HZ ||
      HAL_RCC_GetPCLK2Freq() != BAUD_CLOCK_HZ) {
    return false;
  }

  // The imported MspInit only enables the ports of CubeMX's original pins
  enable_port_clock(miso_.block);
  enable_port_clock(mosi_.block);
  enable_port_clock(sclk_.block);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, miso_, miso_af_);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, mosi_, mosi_af_);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, sclk_, sclk_af_);

  // The imported MX_SPIx_Init swallows HAL errors, so check the handle state
  hal_ = SPI_init(peripheral_.spi_handle, baudrate);
  if (hal_ == nullptr || hal_->State != HAL_SPI_STATE_READY) {
    return false;
  }

  hw_ready_ = true;
  return true;
}

bool SPI::write(uint8_t *tx_data, uint16_t data_len) {
  if (!hw_ready_ || tx_data == nullptr || data_len == 0) {
    return false;
  }
  return HAL_SPI_Transmit(hal_, tx_data, data_len, timeoutMS) == HAL_OK;
}

bool SPI::read(uint8_t *tx_data, uint8_t *rx_data, uint16_t data_len) {
  if (!hw_ready_ || tx_data == nullptr || rx_data == nullptr || data_len == 0) {
    return false;
  }
  return HAL_SPI_TransmitReceive(hal_, tx_data, rx_data, data_len, timeoutMS) ==
         HAL_OK;
}

bool SPI::_validate_spi_pin() {
  // All three pins must be distinct and free
  if (miso_.id == mosi_.id || miso_.id == sclk_.id || mosi_.id == sclk_.id ||
      !pin_is_available(miso_) || !pin_is_available(mosi_) ||
      !pin_is_available(sclk_)) {
    return false;
  }
  uint8_t idx = 0;
  for (const valid_spi_configs &p : spi_peripheral_list) {
    // CubeMX (and the imported spi.c) only generated SPI1, SPI2 and SPI4
    if (p.handle() == SPI3) {
      ++idx;
      continue;
    }
    int miso_af = find_af(p.MISO, miso_);
    int mosi_af = find_af(p.MOSI, mosi_);
    int sclk_af = find_af(p.SCK, sclk_);
    if (miso_af >= 0 && mosi_af >= 0 && sclk_af >= 0 && !occupied_map_[idx]) {
      occupied_map_[idx] = true;
      claim_pin(miso_);
      claim_pin(mosi_);
      claim_pin(sclk_);
      miso_af_ = static_cast<uint8_t>(miso_af);
      mosi_af_ = static_cast<uint8_t>(mosi_af);
      sclk_af_ = static_cast<uint8_t>(sclk_af);
      peripheral_.spi_handle = p.handle();
      peripheral_.MISO = miso_;
      peripheral_.MOSI = mosi_;
      peripheral_.SCLK = sclk_;
      return true;
    }
    ++idx;
  }
  return false;
}
