#include "I2cDriver.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <bitset>
#include <stdint.h>

extern "C" {
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
  // get the instance from the object
  I2C *handle = I2C::handle(hi2c);
  if (handle) {

    handle->isr_internal_callback();
  }
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
  I2C *handle = I2C::handle(hi2c);
  if (handle) {
    handle->isr_error_callback();
  }
}
}
I2C::I2C(Pin SDA, Pin SCL) : sda_{SDA}, scl_{SCL} {
  if (_validate_i2c_pins()) {
    initalized_ = true;
  }
  // If it reaches here than not a valid configurations
}
bool I2C::write(uint8_t slave_address, uint8_t *tx_data, uint16_t data_len) {
  if (!initalized_ || slave_address > 0x7f) {
    return false;
  }

  return HAL_I2C_Master_Transmit(hal_, (slave_address << 1), tx_data, data_len,
                                 timeoutMS) == HAL_OK;
}

bool I2C::read(uint8_t slave_address, uint8_t *rx_data, uint16_t data_len) {
  if (!initalized_ || slave_address > 0x7f) {
    return false;
  }

  return HAL_I2C_Master_Receive(hal_, (slave_address << 1), rx_data, data_len,
                                timeoutMS) == HAL_OK;
}

bool I2C::start_transfer(uint8_t slave_address, uint16_t reg,
                         uint8_t *payload_storage, uint8_t frame_size) {

  if (!initalized_ || streaming_ ||
      HAL_I2C_GetState(hal_) != HAL_I2C_STATE_READY || !payload_storage ||
      frame_size == 0 || slave_address > 0x7F || reg > 0xFF) {
    return false;
  }
  dev_address_ = slave_address;
  mem_address_ = reg;
  frame_size_ = frame_size;
  buf_[0] = payload_storage;
  buf_[1] = payload_storage + frame_size;
  dma_idx_ = 0;
  pending_.store(false, std::memory_order_relaxed);
  consumer_ = xTaskGetCurrentTaskHandle();
  if (consumer_ == nullptr) {
    return false;
  }

  streaming_ = true;
  if (!_arm_next()) {
    streaming_ = false;
    return false;
  }
  return true;
}

bool I2C::_arm_next() {
  return HAL_I2C_Mem_Read_DMA(hal_, dev_address_ << 1, mem_address_,
                              I2C_MEMADD_SIZE_8BIT, buf_[dma_idx_],
                              frame_size_) == HAL_OK;
}
void I2C::stop_transfer() {
  // Reset State
  streaming_ = false;
  // Stop the DMA HAl Transfer
}

bool I2C::_validate_i2c_pins() {
  uint8_t idx = 0;
  for (const valid_i2c_configs &p : i2c_peripheral_list) {
    if ((sda_.global_mask & p.SDA) && (scl_.global_mask & p.SCL)) {
      if (!occupied_map_[idx]) {
        occupied_map_[idx] = true;
        // Assign the Peripheral
        peripheral_.i2c_handle = p.i2c_handle;
        peripheral_.SDA = sda_;
        peripheral_.SCL = scl_;
        hal_ = p.hal_handle;

        // Add to the instance registry
        instance_registry_[idx] = this;
        return true;
      }
    }
    ++idx;
  }
  return false;
}

void I2C::isr_internal_callback() {
  // Slot that just finished filling
  uint32_t filled = dma_idx_;
  bool notify = false;

  if (pending_.load(std::memory_order_acquire)) {
    // if this is true the consumer still holds the thread
    overruns_++;
  } else {
    dma_idx_ ^= 1;
    pending_.store(true, std::memory_order_relaxed); // Ensure that the consudmr
                                                     // does not read from here
    notify = true;
  }

  // Start filling the next slot and see if any errors occur
  if (streaming_ && !_arm_next()) {
    streaming_ = false;
    errors_++;
  }

  if (notify) {
    BaseType_t higherTaskWoken = pdFALSE;
    // Notification value is the slot index (0/1), not the data
    xTaskNotifyFromISR(consumer_, filled, eSetValueWithOverwrite,
                       &higherTaskWoken);
    portYIELD_FROM_ISR(higherTaskWoken);
  }
}

void I2C::isr_error_callback() {
  streaming_ = false;
  errors_++;

  if (consumer_ == nullptr) {
    return;
  }

  // Notify the Consumer that a fault has occured
  BaseType_t higherTaskWoken = pdFALSE;

  xTaskNotifyFromISR(consumer_, ERROR_STATE, eSetValueWithOverwrite,
                     &higherTaskWoken);

  portYIELD_FROM_ISR(higherTaskWoken);
}

uint16_t I2C::get_errors() const { return errors_; }
uint16_t I2C::get_overruns() const { return overruns_; }

I2C *I2C::handle(I2C_HandleTypeDef *hi2c) {
  if (hi2c->Instance == I2C1) {
    return instance_registry_[0];
  } else if (hi2c->Instance == I2C2) {
    return instance_registry_[1];
  } else if (hi2c->Instance == I2C3) {
    return instance_registry_[2];
  } else if (hi2c->Instance == I2C4) {
    return instance_registry_[3];
  } else {
    return nullptr;
  }
}
