#include "MotorControllerTask.h"
#include "GPIODriver.h"
#include "I2cDriver.h"
#include "PWMOut.h"
#include "TaskCommon.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "stm32g474xx.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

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

// Blocking register read: point at `reg`, then read `len` bytes
bool readRegs(I2C &bus, AS5600Register reg, uint8_t *out, uint16_t len) {
  uint8_t r = static_cast<uint8_t>(reg);
  return bus.write(AS5600_ADDRESS, &r, 1) && bus.read(AS5600_ADDRESS, out, len);
}

// STATUS bits: MD = 5 (magnet detected), ML = 4 (too weak), MH = 3 (too strong)
const char *magnetState(uint8_t status) {
  if (!(status & (1 << 5))) {
    return "NONE";
  }
  if (status & (1 << 4)) {
    return "too weak";
  }
  if (status & (1 << 3)) {
    return "too strong";
  }
  return "ok";
}

// 12-bit big-endian value split over a high/low register pair
uint16_t be12(const uint8_t *p) { return ((p[0] & 0x0F) << 8) | p[1]; }


void motorControllerTask(void *) {

  // Testing the PWM output
  PWMOut driver1{PA8}, driver2{PA9}, driver3{PA10};
  printf("PWM init: %d %d %d\n", driver1.init(), driver2.init(),
         driver3.init());

  constexpr float AMP = 0.2f;   // keep low: stalled gimbal motors heat up fast
  constexpr float STEP = 0.05f; // electrical radians per update
  constexpr float TWO_PI = 6.2832f, PHASE = 2.0944f; // 120 degrees
  float angle = 0;
  GPIO gpio_en1{PB1, GPIO::Mode::Output}; // starts low: driver disabled
  printf("EN init: %d\n", gpio_en1.init());
  gpio_en1.write(true);

  while (1) {
    driver1.write(0.5f + AMP * sinf(angle));
    driver2.write(0.5f + AMP * sinf(angle - PHASE));
    driver3.write(0.5f + AMP * sinf(angle + PHASE));
    angle += STEP;
    if (angle > TWO_PI)
      angle -= TWO_PI;
    vTaskDelay(pdMS_TO_TICKS(2));
  }

  printf("EN init: %d\n", gpio_en1.init());

  driver1.write(0.1);
  driver2.write(0.1);
  driver3.write(0.1);

  vTaskDelay(portMAX_DELAY);

  // Create 2 I2c busses with the same address
  I2C gimbalXEncoder = I2C(PB7, PA15); // intializeing i2c1
                                       //   I2C gimbalYEncoder = I2C(PA8, PC4);

  if (!gimbalXEncoder.init()) {
    printf("AS5600: I2C init failed (pins or clock)\n");
  }

  // One-time magnet diagnostics: STATUS, then AGC + MAGNITUDE (0x1A..0x1C)
  uint8_t status = 0;
  uint8_t agc_mag[3] = {};
  if (readRegs(gimbalXEncoder, AS5600Register::STATUS, &status, 1) &&
      readRegs(gimbalXEncoder, AS5600Register::AGC, agc_mag, 3)) {
    printf("AS5600: magnet %s (STATUS=0x%02X) AGC=%u MAGNITUDE=%u\n",
           magnetState(status), status, agc_mag[0], be12(&agc_mag[1]));
  } else {
    printf("AS5600: no reply at 0x%02X (wiring / pull-ups?)\n", AS5600_ADDRESS);
  }

  // TODO: FIgure out how to configure CONF register

  // Stream STATUS, RAW ANGLE and ANGLE (0x0B..0x0F) as one 5-byte frame
  constexpr uint8_t FRAME = 5;
  alignas(4) static uint8_t storage[2 * FRAME]; // two DMA slots
  auto start = [&] {
    return gimbalXEncoder.start_transfer(
        AS5600_ADDRESS, static_cast<uint8_t>(AS5600Register::STATUS), storage,
        FRAME);
  };
  if (!start()) {
    printf("AS5600: start_transfer failed\n");
  }

  uint8_t latest[FRAME] = {};
  uint32_t frames = 0;
  uint16_t last_angle = 0;
  TickType_t last_print = xTaskGetTickCount();

  while (1) {
    // Consume every frame; print a summary every 500 ms
    uint32_t idx;
    if (xTaskNotifyWait(0, 0, &idx, pdMS_TO_TICKS(100)) == pdTRUE) {
      if (idx == I2C::ERROR_STATE) {
        vTaskDelay(pdMS_TO_TICKS(100));
        printf("AS5600: stream error (errors=%u), restart %s\n",
               gimbalXEncoder.get_errors(), start() ? "ok" : "FAILED");
        continue;
      }
      memcpy(latest, gimbalXEncoder.frame(idx), FRAME);
      gimbalXEncoder.release();
      frames++;
    }

    TickType_t now = xTaskGetTickCount();
    uint32_t elapsed_ms = (now - last_print) * 1000 / configTICK_RATE_HZ;
    if (elapsed_ms < 500) {
      continue;
    }
    if (frames == 0) {
      // Stream stopped without an error reaching us: try to restart it
      printf("AS5600: no frames in %lu ms (errors=%u), restart %s\n",
             (unsigned long)elapsed_ms, gimbalXEncoder.get_errors(),
             start() ? "ok" : "failed");
    } else {
      uint16_t raw = be12(&latest[1]);
      uint16_t angle = be12(&latest[3]);
      uint32_t tenths = (angle * 3600u + 2048) / 4096; // 0.1 degree units
      int delta = (angle - last_angle) & 0x0FFF;       // shortest way round
      if (delta > 2048) {
        delta -= 4096;
      }
      printf("angle %4u = %3lu.%lu deg | raw %4u | moved %+5d | magnet %-10s"
             " | %4lu frames/s | overruns %u | errors %u\n",
             angle, (unsigned long)(tenths / 10), (unsigned long)(tenths % 10),
             raw, delta, magnetState(latest[0]),
             (unsigned long)(frames * 1000 / elapsed_ms),
             gimbalXEncoder.get_overruns(), gimbalXEncoder.get_errors());
      last_angle = angle;
    }
    frames = 0;
    last_print = now;
  }
}
//   if (!gimbalYEncoder.start_transfer(AS5600_ADDRESS, uint16_t reg, uint8_t
//   *payload_storage, uint8_t frame_size)){

//   }

} // namespace

TaskHandle_t createMotorControllerTask() {
  TaskHandle_t handle = nullptr;
  // Bigger than tasks::STACK_SIZE: holds an I2C object and calls printf.
  // One above default so it runs as soon as a DMA frame arrives instead of
  // waiting its turn behind tasks that spin.
  xTaskCreate(motorControllerTask, "Motor Controller Task", 512, nullptr,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
