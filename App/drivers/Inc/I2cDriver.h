#ifndef I2C_DRIVER_H
#define I2C_DRIVER_H

#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <array>
#include <bitset>
#include <stdint.h>

/* Interupt specific patterns*/
extern "C" {
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c);
}

class I2C {
private:
  bool initalized = false;
  i2c_peripheral *peripheral;
  inline static std::bitset<I2C_INSTANCE_LEN> occupied_map;
  Pin sda;
  Pin scl;

  bool _validate_i2c_pins();

  std::array<I2C *, I2C_INSTANCE_LEN> instance_registry{
      {nullptr, nullptr, nullptr, nullptr}};

public:
  I2C(Pin SDA, Pin SCL);
  void write(uint8_t slave_address, uint8_t *tx_data, uint16_t data_len);
  void read(uint8_t slave_address, uint8_t *rx_data, uint16_t data_len);
  void start_transfer(uint8_t slave_address);
  void stop_transfer();

  /* Specifically for the ISR*/
  static I2C *handle(I2C_HandleTypeDef *hi2c);
  void isr_internal_callback();
};

#endif /* I2C_DRIVER_H */