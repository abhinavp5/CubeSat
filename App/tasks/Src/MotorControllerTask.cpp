#include "MotorControllerTask.h"
#include "I2cDriver.h"
#include "TaskCommon.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g474xx.h"
#include <stdint.h>
#include <stdio.h>

namespace {

// Important Registers for the AS5600
/*
Typical Sequence
1. read STATUS and check that MD =1 (magnet dected)
2.


*/

enum class AS5600Register : uint8_t {
  ZMCO = 0x00,

  ZPOS_H = 0x01,
  ZPOS_L = 0x02,

  MPOS_H = 0x03,
  MPOS_L = 0x04,

  MANG_H = 0x05,
  MANG_L = 0x06,

  CONF_H = 0x07,
  CONF_L = 0x08,

  STATUS = 0x0B,

  RAW_H = 0x0C,
  RAW_L = 0x0D,

  ANGLE_H = 0x0E,
  ANGLE_L = 0x0F,

  AGC = 0x1A,

  MAG_H = 0x1B,
  MAG_L = 0x1C,

  BURN = 0xFF
};

constexpr uint8_t AS5600_ADDRESS = 0x36; // fixed 7-bit address

void motorControllerTask(void *) {
  while (1) {
    printf("MONITOR AND PRINT WORKING");
    vTaskDelay(pdMS_TO_TICKS(500));
  }

  // Create 2 I2c busses with the same address
  I2C gimbalXEncoder = I2C(PB7, PA15); // intializeing i2c1
                                       //   I2C gimbalYEncoder = I2C(PA8, PC4);

  gimbalXEncoder.init();
  // Check bit 5 of status register for MD == 1
  //
  uint8_t status_register_address =
      static_cast<uint8_t>(AS5600Register::STATUS);
  uint8_t status_register_value = 0;
  bool read_ok = gimbalXEncoder.write(AS5600_ADDRESS, &status_register_address,
                                      sizeof(uint8_t)) &&
                 gimbalXEncoder.read(AS5600_ADDRESS, &status_register_value,
                                     sizeof(uint8_t));
  bool MD = status_register_value & (1 << 5); // 5th bit bitmase
  if (MD) {
    // UART Print
    while (1) {
      printf("AS5600: magnet detected (STATUS=0x%02X)\n",
             status_register_value);
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  } else {
    // UART Print
    while (1) {
      printf("AS5600: %s (STATUS=0x%02X)\n",
             read_ok ? "no magnet" : "I2C read failed", status_register_value);
      vTaskDelay(pdMS_TO_TICKS(500));
    }
  }
  // TODO: FIgure out how to configure CONF register

  // TODO: start registr trasnfer to read RAW_ANGLE register
}
//   if (!gimbalYEncoder.start_transfer(AS5600_ADDRESS, uint16_t reg, uint8_t
//   *payload_storage, uint8_t frame_size)){

//   }

} // namespace

TaskHandle_t createMotorControllerTask() {
  TaskHandle_t handle = nullptr;
  // Bigger than tasks::STACK_SIZE: holds an I2C object and calls printf
  xTaskCreate(motorControllerTask, "Motor Controller Task", 512, nullptr,
              tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}
