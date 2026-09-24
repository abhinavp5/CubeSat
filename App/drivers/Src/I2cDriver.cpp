#include "I2cDriver.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g4xx_hal.h"
#include <bitset>
#include <stdint.h>

extern "C" {

void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
  // get the instace from the object
  I2C *handle = I2C::handle(hi2c);
  if (handle) {
    handle->isr_internal_callback();
  }
}
}

I2C::I2C(Pin SDA, Pin SCL) {
  if (_validate_i2c_pins()) {
    initalized = true;
  }
  // If it reaches here than not a valid configuraitons
}

bool I2C::_validate_i2c_pins() {
  uint8_t idx = 0;
  for (const valid_i2c_configs &p : i2c_peripheral_list) {
    if ((sda.global_mask & p.SDA) && (scl.global_mask & p.SCL)) {
      if (!occupied_map[idx]) {
        occupied_map[idx] = true;
        // Assign the Peripheral
        peripheral->i2c_handle = p.i2c_handle;
        peripheral->SDA = sda;
        peripheral->SCL = scl;

        // Add to the instance registry
        instance_registry[idx] = this;
        return true;
      }
    }
    idx++;
  }
  return false;
}

void isr_internal_callback() {
  // Start DMA trasnaction to fill the other buffer
  // while thats happening copy the filled buffer buffer into the freertos queue
  // Ensure that the queue is being trasnferre to a ring buffer that is thread
  // safe, lock–freee
}
I2C *I2C::handle(I2C_HandleTypeDef *hi2c) {}
