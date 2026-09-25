#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include "FreeRTOS.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include "task.h"
#include <array>
#include <atomic>
#include <bitset>
#include <stdint.h>

/* Interupt specific patterns*/
extern "C" {
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c);
void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c);
}

class I2C {
private:
  bool initalized_ = false;
  i2c_peripheral peripheral_{};
  I2C_HandleTypeDef *hal_ = nullptr; // HAL handle (&hi2cN) used for DMA calls
  inline static std::bitset<I2C_INSTANCE_LEN> occupied_map_;
  Pin sda_;
  Pin scl_;
  uint8_t dev_address_; // tradiaiontall 7 bits longs in i2c
  uint16_t mem_address_;

  uint8_t *buf_[2] = {nullptr, nullptr};
  uint8_t frame_size_ = 0;           // size of one slot in bytes
  volatile uint8_t dma_idx_ = 0;     // current slot being written to by DMA
  std::atomic<bool> pending_{false}; // consumer still holds the other slot
  volatile bool streaming_ = false;
  volatile uint16_t errors_ = 0;
  volatile uint16_t overruns_ = 0; // Count of how many times the producer is
                                   // able to write faster than the consumer
  // Only place into Message Buffer
  TaskHandle_t consumer_ = nullptr;
  bool _validate_i2c_pins();
  bool _arm_next();
  inline static std::array<I2C *, I2C_INSTANCE_LEN> instance_registry_{
      {nullptr, nullptr, nullptr, nullptr}};
  static constexpr uint32_t timeoutMS = 25;

public:
  static constexpr uint32_t ERROR_STATE = UINT32_MAX;
  I2C(Pin SDA, Pin SCL);
  bool write(uint8_t slave_address, uint8_t *tx_data, uint16_t data_len);
  bool read(uint8_t slave_address, uint8_t *rx_data, uint16_t data_len);
  bool start_transfer(uint8_t slave_address, uint16_t reg,
                      uint8_t *payload_storage, uint8_t frame_size);
  void stop_transfer();
  uint16_t get_errors() const;
  uint16_t get_overruns() const;

  /* Consumer side: idx comes from the task notification value. Call release()
   * once done with the frame so DMA may reuse that slot. */
  const uint8_t *frame(uint32_t idx) const { return buf_[idx & 1]; }
  uint8_t frame_size() const { return frame_size_; }
  void release() { pending_.store(false, std::memory_order_release); }

  /* Specifically for the ISR*/
  static I2C *handle(I2C_HandleTypeDef *hi2c);
  void isr_internal_callback();
  void isr_error_callback();
};
#endif /* I2C_DRIVER_H */
