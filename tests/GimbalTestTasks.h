#ifndef GIMBAL_TEST_TASKS_H
#define GIMBAL_TEST_TASKS_H

// Small tasks used only for the bench tests. They call the same driver
// classes as the flight code; they just get their commands from the serial
// terminal instead of from the ADCS.
//
//   Test 2  createEncoderTestTask (one per encoder) + createConsoleTask
//   Test 3  createOpenLoopTestTask                  + createConsoleTask
//   Test 4  createGimbalAxisTask (one per axis)     + createConsoleTask
//   Test 5  createSweepTestTask (one per axis, no console: serial + LED)


#include "Encoder.h"
#include "FreeRTOS.h"
#include "GPIODriver.h"
#include "ServoMotor.h"
#include "task.h"

struct EncoderTestTaskConfig {
  const char *name;
  int axis_index; // gimbal::kAxisX or gimbal::kAxisY (where to publish)
  Encoder *encoder;
};

struct OpenLoopTestTaskConfig {
  ServoMotor *motor_x; // either may be nullptr
  ServoMotor *motor_y;
};

struct ConsoleTaskConfig {
  int test_number; // 2, 3 or 4
  GPIO *led;       // toggled on every status print; may be nullptr
};

struct SweepTestTaskConfig {
  ServoMotor *motor;
  Encoder *encoder;
  GPIO *led; // status LED (GPIO::init() already called); may be nullptr.
             // Give it to one axis only: two tasks blinking one LED hides
             // which axis failed.
  const char *name = "Sweep"; // prefix for the serial messages
  uint32_t start_delay_ms = 0; // wait before calibrating, so two motors don't
                               // pull calibration current at the same time
  float sweep_sign = 1.0f; // +1: swing toward +180 deg on this encoder; -1:
                           // toward -180 deg. Flip it when an axis turns the
                           // opposite way to the other one.
};

// Every config must stay alive forever (make it static).
TaskHandle_t createEncoderTestTask(EncoderTestTaskConfig *config);
TaskHandle_t createOpenLoopTestTask(OpenLoopTestTaskConfig *config);
TaskHandle_t createConsoleTask(ConsoleTaskConfig *config);
TaskHandle_t createSweepTestTask(SweepTestTaskConfig *config);


#endif /* GIMBAL_TEST_TASKS_H */
