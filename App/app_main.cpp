#include "app_main.h"

#include "AdcsTask.h"
#include "CanTask.h"
#include "DownlinkTask.h"
#include "Encoder.h"
#include "GPIODriver.h"
#include "GimbalAxis.h"
#include "GimbalAxisTask.h"
#include "GimbalShared.h"
#include "GimbalTestTasks.h"
#include "HousekeepingTask.h"
#include "ModeManagerTask.h"
#include "MotorControllerTask.h"
#include "ReadFromCameraTask.h"
#include "ServoMotor.h"
#include "SpaceCanControllerTask.h"
#include "WriteToFlashTask.h"
#include "adcs.h"
#include "pindef.h"
#include "test_config.h"
#include <stdio.h>

/*
Sensors to wire
- ADCS --> current attitude x: y: z: w/ CAN from ADCS board


FROM ADCS
heading vectors as quaternions –– testament from the ADCS group

- calibrated imu on the plate tells us the current position so that we can also
what what true gravity south is

- also camera --> seralizer on 2nd pcb --> flex wire --> main pcb deserialize
-->
- encoder tells
- based on adcs data and current imu data --> tells motor driver how to move to
stablize,

1. x and y motor controls and controller positions
    -
2. Camera controller
    - might be on the CM4
3. SPI NOR flash
    - SPI interface
4. Motor Drivers
5. CAN Communication
6. external crystal
7. cm4 –

*/

namespace {

// ---- Gimbal hardware ----
// Pins from the test plan (NUCLEO-G474RE). Check them against the PCB.
//   Motor X: IN1/IN2/IN3 = PC0/PC1/PC2 (TIM1 CH1-3), EN tied to 3V3 -> NC
//   Motor Y: IN1/IN2/IN3 = PA0/PA1/PB10 (TIM2 CH1-3). PB10, not PA2: PA2 is
//            the debug UART (printf), so it can't be a motor pin too.
//   Encoder X: SDA/SCL = PC9/PC8 (I2C3)
//   Encoder Y: SDA/SCL = PC7/PC6 (I2C4)
ServoMotor &motorX() {
  static ServoMotor m{NC, PC0, PC1, PC2};
  return m;
}
ServoMotor &motorY() {
  static ServoMotor m{NC, PA0, PA1, PB10};
  return m;
}
Encoder &encoderX() {
  static Encoder e{PC9, PC8};
  return e;
}
Encoder &encoderY() {
  static Encoder e{PC7, PC6};
  return e;
}

void report(const char *what, bool ok) {
  printf("%s %s\n", what, ok ? "ok" : "FAILED (pins taken or invalid?)");
}

// Both axis tasks, used by Test 3 and by flight
[[maybe_unused]] void startGimbalAxes(GimbalAxis::Mode mode) {
  static GimbalAxis axis_x{motorX(), encoderX()};
  static GimbalAxis axis_y{motorY(), encoderY()};
  // Hardware init here, before the tasks run, so two tasks never claim pins
  // or touch clock registers at the same time
  report("Gimbal X init", axis_x.init());
  report("Gimbal Y init", axis_y.init());

  static GimbalAxisTaskConfig cfg_x{"Gimbal X", gimbal::kAxisX, &axis_x,
                                    &encoderX(), mode};
  static GimbalAxisTaskConfig cfg_y{"Gimbal Y", gimbal::kAxisY, &axis_y,
                                    &encoderY(), mode};
  createGimbalAxisTask(&cfg_x);
  createGimbalAxisTask(&cfg_y);
}

} // namespace

// Called once from StartDefaultTask (Core/Src/app_freertos.c) after the
// scheduler is already running. The default task has a higher priority than
// the tasks created here, so they only start running once this returns.
void app_main() {
  // Setup for the SPI ADCS task
  //  Queues
  // static QueueHandle_t Adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  // // Share instances
  // static Adcs adcs{PA6, PA7, PA5, PA4};
  // createAdcsTask(&adcs, &Adcs_queue);

  // // Heartbeat on PE10 (package pin 41). Scope a 5 Hz square wave.
  GPIO diode_test_pin{PE10, GPIO::Mode::Output};
  if (!diode_test_pin.init()) {
    printf("PE10 init FAILED\n");
  }
  for (;;) {
    diode_test_pin.toggle();
    vTaskDelay(pdMS_TO_TICKS(100));
  }

  // #if GIMBAL_TEST_NUMBER == 1
  //   // ---- Test 1: encoders only ----
  //   report("Encoder X init", encoderX().init());
  //   report("Encoder Y init", encoderY().init());
  //   static GPIO led{PA5, GPIO::Mode::Output}; // NUCLEO user LED (LD2)
  //   led.init();
  //   static EncoderTestTaskConfig enc_x{"Encoder X", gimbal::kAxisX,
  //   &encoderX()}; static EncoderTestTaskConfig enc_y{"Encoder Y",
  //   gimbal::kAxisY, &encoderY()}; createEncoderTestTask(&enc_x);
  //   createEncoderTestTask(&enc_y);
  //   static ConsoleTaskConfig console{1, &led};
  //   createConsoleTask(&console);

  // #elif GIMBAL_TEST_NUMBER == 2
  // ---- Test 2: open loop, no encoders ----
  //   report("Motor X init", motorX().init());
  //   report("Motor Y init", motorY().init());
  //   static OpenLoopTestTaskConfig open_loop{&motorX(), &motorY()};
  //   createOpenLoopTestTask(&open_loop);
  //   static ConsoleTaskConfig console{2, nullptr};
  //   createConsoleTask(&console);

  // #elif GIMBAL_TEST_NUMBER == 3
  //   // ---- Test 3: closed loop, targets typed over serial ----
  //   startGimbalAxes(GimbalAxis::Mode::Correct);
  //   static ConsoleTaskConfig console{3, nullptr};
  //   createConsoleTask(&console);

#elif GIMBAL_TEST_NUMBER == 4
  // ---- Test 4: sweep motor X between 0 and 180 deg, no serial ----
  // The LED shows status (blink codes in GimbalTestTasks.cpp). PA5 is the
  // NUCLEO's LD2; on the PCB use any free pin. To test Y use
  // motorY()/encoderY().
  static GPIO led{PA5, GPIO::Mode::Output};
  led.init();
  static SweepTestTaskConfig sweep{&motorX(), &encoderX(), &led};
  createSweepTestTask(&sweep);

#else
  // ---- Flight ----
  // static: tasks read these after app_main returns
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{PA6, PA7, PA5};

  //   startGimbalAxes(GimbalAxis::Mode::Correct);
  //   createCanTask();
  //   createWriteToFlashTask();
  //   createAdcsTask(&adcs, &adcs_queue);
  //   createMotorControllerTask(&adcs, &adcs_queue);
  //   createReadFromCameraTask();
  // #endif
}

/*
#include "app_main.h"

#include "AdcsTask.h"
#include "CanTask.h"
#include "DownlinkTask.h"
#include "HousekeepingTask.h"
#include "ModeManagerTask.h"
#include "MotorControllerTask.h"
#include "ReadFromCameraTask.h"
#include "SpaceCanControllerTask.h"
#include "WriteToFlashTask.h"
#include "adcs.h"
#include "pindef.h"


Sensors to wire
- ADCS --> current attitude x: y: z: w/ CAN from ADCS board


FROM ADCS
heading vectors as quaternions –– testament from the ADCS group

- calibrated imu on the plate tells us the current position so that we can also
what what true gravity south is

- also camera --> seralizer on 2nd pcb --> flex wire --> main pcb deserialize
-->
- encoder tells
- based on adcs data and current imu data --> tells motor driver how to move to
stablize,

1. x and y motor controls and controller positions
    -
2. Camera controller
    - might be on the CM4
3. SPI NOR flash
    - SPI interface
4. Motor Drivers
5. CAN Communication
6. external crystal
7. cm4 –



// Called once from StartDefaultTask (Core/Src/app_freertos.c) after the
// scheduler is already running, so tasks created here start immediately.
void app_main() {

  //  Queues
  QueueHandle_t Adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  // Share instances
  static Adcs adcs{PA6, PA7, PA5};

  createCanTask();
  createWriteToFlashTask();
  createAdcsTask(&adcs, &Adcs_queue);
  createMotorControllerTask(&adcs, &Adcs_queue);
  createReadFromCameraTask();
}

*/
