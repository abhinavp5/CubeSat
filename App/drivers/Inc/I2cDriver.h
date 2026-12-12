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
  bool initialized_ = false; // pins valid and peripheral claimed
  bool hw_ready_ = false;   // init() configured clocks, pins, I2C and DMA
  i2c_peripheral peripheral_{};
  uint8_t index_ = 0;  // 0..3 -> I2C1..I2C4
  uint8_t sda_af_ = 0; // GPIO alternate function for each pin
  uint8_t scl_af_ = 0;
  I2C_HandleTypeDef *hal_ = nullptr; // hi2cN from the imported i2c.c
  DMA_HandleTypeDef hdma_rx_{};      // RX DMA channel for start_transfer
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
  // Polled transfers time out on the wall clock, and lower-priority callers
  // get switched out mid-transfer for tens of ms on the 16 MHz CPU
  static constexpr uint32_t timeoutMS = 250;
  bool polled_ok(HAL_StatusTypeDef status);

public:
  static constexpr uint32_t ERROR_STATE = UINT32_MAX;

  // compute_timing() in the imported i2c.c holds CubeMX's TIMINGR values for a
  // 16 MHz I2C kernel clock (PCLK1 = HSI); init() refuses to run if
  // PCLK1 is not 16 MHz; recompute (CubeMX timing calculator) if it changes.
  static constexpr uint32_t TIMING_CLOCK_HZ = 16000000;

  // Only validates and claims the pins; touches no hardware, so it is safe to
  // construct before HAL_Init()/SystemClock_Config().
  I2C(Pin SDA, Pin SCL);

  // Enables clocks, configures the pins, the I2C peripheral, its RX DMA
  // channel and interrupts. Call once after SystemClock_Config().
  bool init(uint32_t baudrate = 100000); // 100000, 400000 or 1000000
  bool write(uint8_t slave_address, uint8_t *tx_data, uint16_t data_len);
  bool read(uint8_t slave_address, uint8_t *rx_data, uint16_t data_len);
  bool start_transfer(uint8_t slave_address, uint16_t reg,
                      uint8_t *payload_storage, uint8_t frame_size);
  void stop_transfer();
  uint16_t get_errors() const;
  uint16_t get_overruns() const;
  bool get_initialized() const;

  /* Consumer side: idx comes from the task notification value. Call release()
   * once done with the frame so DMA may reuse that slot. */
  const uint8_t *frame(uint32_t idx) const { return buf_[idx & 1]; }
  uint8_t frame_size() const { return frame_size_; }
  void release() { pending_.store(false, std::memory_order_release); }

  /* Specifically for the ISR*/
  static I2C *handle(I2C_HandleTypeDef *hi2c);
  static void irq_event(uint8_t idx);
  static void irq_error(uint8_t idx);
  static void irq_dma(uint8_t idx);
  void isr_internal_callback();
  void isr_error_callback();
};
#endif /* I2C_DRIVER_H */
