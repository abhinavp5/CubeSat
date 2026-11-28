#include "SpiDriver.h"
#include "FreeRTOS.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include "task.h"
#include <cstring>

// Imported CubeMX code, Platform/STM32G474VET3/Src/spi.c
extern "C" {
SPI_HandleTypeDef *SPI_init(SPI_TypeDef *inst, uint32_t baudrate);
void HAL_SPI_MspInit_custom(SPI_TypeDef *inst, Pin pin, uint8_t af);

void HAL_SPI_RxCpltCallback(SPI_HandleTypeDef *hspi) {
  if (SPI *spi = SPI::from_hal(hspi)) {
    spi->isr_rx();
  }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi) {
  if (SPI *spi = SPI::from_hal(hspi)) {
    spi->isr_error();
  }
}

void SPI1_IRQHandler(void) { SPI::irq(0); }
void SPI2_IRQHandler(void) { SPI::irq(1); }
void SPI4_IRQHandler(void) { SPI::irq(3); }
}

SPI::SPI(Pin MISO, Pin MOSI, Pin SCLK, Pin CS, bool pulse_cs_per_byte)
    : miso_{MISO}, mosi_{MOSI}, sclk_{SCLK}, cs_{CS},
      pulse_cs_per_byte_{pulse_cs_per_byte} {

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
  enable_port_clock(cs_.block);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, miso_, miso_af_);
  // Pull MISO down so a silent slave reads 0x00 instead of floating.
  GPIO_InitTypeDef miso_cfg{};
  miso_cfg.Pin = miso_.block_mask;
  miso_cfg.Mode = GPIO_MODE_AF_PP;
  miso_cfg.Pull = GPIO_PULLDOWN;
  miso_cfg.Speed = GPIO_SPEED_FREQ_LOW;
  miso_cfg.Alternate = miso_af_;
  HAL_GPIO_Init(miso_.block, &miso_cfg);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, mosi_, mosi_af_);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, sclk_, sclk_af_);

  // Set the output latch before changing the pin mode: CS must idle high.
  HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_SET);
  GPIO_InitTypeDef cs_cfg{};
  cs_cfg.Pin = cs_.block_mask;
  cs_cfg.Mode = GPIO_MODE_OUTPUT_PP;
  cs_cfg.Pull = GPIO_NOPULL;
  cs_cfg.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(cs_.block, &cs_cfg);

  // The imported MX_SPIx_Init swallows HAL errors, so check the handle state
  hal_ = SPI_init(peripheral_.spi_handle, baudrate);
  if (hal_ == nullptr || hal_->State != HAL_SPI_STATE_READY) {
    return false;
  }

  hw_ready_ = true;
  return true;
}

bool SPI::listen(uint8_t *rx, uint8_t *latest, uint16_t len) {
  if (!initialized_ || hw_ready_ || slave_ || rx == nullptr || latest == nullptr ||
      len == 0) {
    return false;
  }
  if (HAL_RCC_GetPCLK1Freq() != BAUD_CLOCK_HZ ||
      HAL_RCC_GetPCLK2Freq() != BAUD_CLOCK_HZ) {
    return false;
  }

  enable_port_clock(miso_.block);
  enable_port_clock(mosi_.block);
  enable_port_clock(sclk_.block);
  enable_port_clock(cs_.block);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, miso_, miso_af_);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, mosi_, mosi_af_);
  HAL_SPI_MspInit_custom(peripheral_.spi_handle, sclk_, sclk_af_);
  // NSS uses the same alternate function as SCK on this part. Pull up so a
  // disconnected master looks deselected.
  GPIO_InitTypeDef cs_cfg{};
  cs_cfg.Pin = cs_.block_mask;
  cs_cfg.Mode = GPIO_MODE_AF_PP;
  cs_cfg.Pull = GPIO_PULLUP;
  cs_cfg.Speed = GPIO_SPEED_FREQ_LOW;
  cs_cfg.Alternate = sclk_af_;
  HAL_GPIO_Init(cs_.block, &cs_cfg);

  hal_ = SPI_init(peripheral_.spi_handle, 1000000);
  if (hal_ == nullptr) {
    return false;
  }
  hal_->Init.Mode = SPI_MODE_SLAVE;
  hal_->Init.NSS = SPI_NSS_HARD_INPUT;
  if (HAL_SPI_Init(hal_) != HAL_OK || hal_->State != HAL_SPI_STATE_READY) {
    return false;
  }

  IRQn_Type irq = SPI1_IRQn;
  if (peripheral_.spi_handle == SPI2) {
    irq = SPI2_IRQn;
  } else if (peripheral_.spi_handle == SPI4) {
    irq = SPI4_IRQn;
  }
  HAL_NVIC_SetPriority(irq, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
  HAL_NVIC_EnableIRQ(irq);

  slave_rx_ = rx;
  slave_latest_ = latest;
  slave_len_ = len;
  slave_ready_.store(false, std::memory_order_relaxed);
  slave_errors_.store(0, std::memory_order_relaxed);
  registry_[index_] = this;
  slave_ = true;
  hw_ready_ = true;
  if (!_arm_slave()) {
    slave_ = false;
    hw_ready_ = false;
    registry_[index_] = nullptr;
    return false;
  }
  return true;
}

bool SPI::_arm_slave() {
  if (HAL_SPI_GetState(hal_) != HAL_SPI_STATE_READY) {
    return false;
  }
  return HAL_SPI_Receive_IT(hal_, slave_rx_, slave_len_) == HAL_OK;
}

bool SPI::take(uint8_t *dst) {
  if (!slave_ || dst == nullptr) {
    return false;
  }
  taskENTER_CRITICAL();
  const bool got = slave_ready_.load(std::memory_order_relaxed);
  if (got) {
    memcpy(dst, slave_latest_, slave_len_);
    slave_ready_.store(false, std::memory_order_relaxed);
  }
  taskEXIT_CRITICAL();
  return got;
}

uint16_t SPI::take_errors() {
  return slave_errors_.exchange(0, std::memory_order_relaxed);
}

void SPI::recover() {
  if (!slave_ || HAL_SPI_GetState(hal_) != HAL_SPI_STATE_BUSY_RX) {
    return;
  }
  if (HAL_GPIO_ReadPin(cs_.block, cs_.block_mask) != GPIO_PIN_SET) {
    return;
  }
  // Still waiting for the first clock, or the IRQ is about to finish the frame.
  if (hal_->RxXferCount == 0 || hal_->RxXferCount == hal_->RxXferSize) {
    return;
  }
  (void)HAL_SPI_Abort(hal_);
  slave_errors_.fetch_add(1, std::memory_order_relaxed);
  (void)_arm_slave();
}

void SPI::isr_rx() {
  memcpy(slave_latest_, slave_rx_, slave_len_);
  slave_ready_.store(true, std::memory_order_release);
  if (!_arm_slave()) {
    slave_errors_.fetch_add(1, std::memory_order_relaxed);
  }
}

void SPI::isr_error() {
  slave_errors_.fetch_add(1, std::memory_order_relaxed);
  (void)_arm_slave();
}

SPI *SPI::from_hal(SPI_HandleTypeDef *hspi) {
  for (SPI *spi : registry_) {
    if (spi != nullptr && spi->hal_ == hspi) {
      return spi;
    }
  }
  return nullptr;
}

void SPI::irq(uint8_t idx) {
  if (SPI *spi = registry_[idx]) {
    HAL_SPI_IRQHandler(spi->hal_);
  }
}

bool SPI::write(uint8_t *tx_data, uint16_t data_len) {
  if (!hw_ready_ || slave_ || tx_data == nullptr || data_len == 0) {
    return false;
  }
  if (pulse_cs_per_byte_) {
    for (uint16_t i = 0; i < data_len; ++i) {
      HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_RESET);
      const HAL_StatusTypeDef status =
          HAL_SPI_Transmit(hal_, &tx_data[i], 1, timeoutMS);
      HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_SET);
      if (status != HAL_OK) {
        return false;
      }
    }
    return true;
  }
  HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_RESET);
  const HAL_StatusTypeDef status =
      HAL_SPI_Transmit(hal_, tx_data, data_len, timeoutMS);
  HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_SET);
  return status == HAL_OK;
}

bool SPI::read(uint8_t *tx_data, uint8_t *rx_data, uint16_t data_len) {
  if (!hw_ready_ || slave_ || tx_data == nullptr || rx_data == nullptr ||
      data_len == 0) {
    return false;
  }
  if (pulse_cs_per_byte_) {
    for (uint16_t i = 0; i < data_len; ++i) {
      HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_RESET);
      const HAL_StatusTypeDef status =
          HAL_SPI_TransmitReceive(hal_, &tx_data[i], &rx_data[i], 1, timeoutMS);
      HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_SET);
      if (status != HAL_OK) {
        return false;
      }
    }
    return true;
  }
  HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_RESET);
  const HAL_StatusTypeDef status =
      HAL_SPI_TransmitReceive(hal_, tx_data, rx_data, data_len, timeoutMS);
  HAL_GPIO_WritePin(cs_.block, cs_.block_mask, GPIO_PIN_SET);
  return status == HAL_OK;
}

bool SPI::_validate_spi_pin() {
  if (miso_.id == mosi_.id || miso_.id == sclk_.id || mosi_.id == sclk_.id ||
      cs_.id == miso_.id || cs_.id == mosi_.id || cs_.id == sclk_.id ||
      !pin_is_available(miso_) || !pin_is_available(mosi_) ||
      !pin_is_available(sclk_) || !pin_is_available(cs_)) {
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
      claim_pin(cs_);
      index_ = idx;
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
