#include "app_main.h"

#include "AdcsTask.h"
#include "CanTask.h"
#include "DownlinkTask.h"
#include "Encoder.h"
#include "GPIODriver.h"
#include "GimbalAxis.h"
#include "GimbalAxisTask.h"
#include "GimbalControlTask.h"
#include "GimbalShared.h"
#include "GimbalTestTasks.h"
#include "HousekeepingTask.h"
#include "ModeManagerTask.h"
#include "MotorControllerTask.h"
#include "ReadFromCameraTask.h"
#include "ServoMotor.h"
#include "SpaceCanControllerTask.h"
#include "UsbSerial.h"
#include "WriteToFlashTask.h"
#include "adcs.h"
#include "board_pins.h"
#include "ina226.h"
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
// Pins for the NUCLEO bench and the PCB are in board_pins.h (TEST_MODE).
ServoMotor &motorX() {
  static ServoMotor m{MOTOR_X_EN, MOTOR_X_U, MOTOR_X_V, MOTOR_X_W};
  return m;
}
ServoMotor &motorY() {
  static ServoMotor m{MOTOR_Y_EN, MOTOR_Y_U, MOTOR_Y_V, MOTOR_Y_W};
  return m;
}
Encoder &encoderX() {
  static Encoder e{ENCODER_X_SDA, ENCODER_X_SCL};
  return e;
}
Encoder &encoderY() {
  static Encoder e{ENCODER_Y_SDA, ENCODER_Y_SCL};
  return e;
}

void report(const char *what, bool ok) {
  printf("%s %s\n", what, ok ? "ok" : "FAILED (pins taken or invalid?)");
}

// Both axis tasks, used by Test 4 and by flight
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
#if TEST_MODE == PCB
  // Give the PC time to open the USB port so the init reports below are seen
  usb_serial_wait_connected(pdMS_TO_TICKS(5000));
#endif

  // Why the chip last reset. BOR = supply dropped (also set at power-up);
  // PIN only = the reset pin (button, ST-LINK, or noise on NRST); SOFTWARE =
  // flashing or a software reset; WATCHDOG = a watchdog fired.
  printf("\nReset cause:%s%s%s%s%s%s\n",
         __HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) ? " BOR(supply)" : "",
         __HAL_RCC_GET_FLAG(RCC_FLAG_PINRST) ? " PIN" : "",
         __HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) ? " SOFTWARE" : "",
         __HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) ? " WATCHDOG" : "",
         __HAL_RCC_GET_FLAG(RCC_FLAG_LPWRRST) ? " LOW-POWER" : "",
         __HAL_RCC_GET_FLAG(RCC_FLAG_OBLRST) ? " OPTION-BYTES" : "");
  __HAL_RCC_CLEAR_RESET_FLAGS();

#if GIMBAL_TEST_NUMBER == 1
  // ---- Test 1: LED blink. Proves the firmware, clocks and FreeRTOS run ----
  static GPIO led{STATUS_LED, GPIO::Mode::Output};
  led.init();
  for (;;) {
    led.toggle();
    vTaskDelay(pdMS_TO_TICKS(500));
  }

#elif GIMBAL_TEST_NUMBER == 2
  // ---- Test 2: encoders only ----
  report("Encoder X init", encoderX().init());
  report("Encoder Y init", encoderY().init());
  static GPIO led{STATUS_LED, GPIO::Mode::Output};
  led.init();
  static EncoderTestTaskConfig enc_x{"Encoder X", gimbal::kAxisX, &encoderX()};
  static EncoderTestTaskConfig enc_y{"Encoder Y", gimbal::kAxisY, &encoderY()};
  createEncoderTestTask(&enc_x);
  createEncoderTestTask(&enc_y);
  static ConsoleTaskConfig console{2, &led};
  createConsoleTask(&console);

#elif GIMBAL_TEST_NUMBER == 3
  // ---- Test 3: open loop, no encoders ----
  report("Motor X init", motorX().init());
  report("Motor Y init", motorY().init());
  static OpenLoopTestTaskConfig open_loop_x{&motorX(), nullptr};
  static OpenLoopTestTaskConfig open_loop_y{&motorY(), nullptr};
  createOpenLoopTestTask(&open_loop_x);
  createOpenLoopTestTask(&open_loop_y);

  static ConsoleTaskConfig console{3, nullptr};
  createConsoleTask(&console);

#elif GIMBAL_TEST_NUMBER == 4
  // ---- Test 4: closed loop, targets typed over serial ----
  startGimbalAxes(GimbalAxis::Mode::Correct);
  static ConsoleTaskConfig console{4, nullptr};
  createConsoleTask(&console);

#elif GIMBAL_TEST_NUMBER == 5
  // ---- Test 5: sweep motors X and Y between 0 and 180 deg ----
  // Each axis prints its progress / failure reason over serial. The LED shows
  // motor X's status only (blink codes in GimbalTestTasks.cpp).
  // Init here, before the tasks run, so two tasks never claim pins or touch
  // clock registers at the same time (same as startGimbalAxes).
  report("Motor X init", motorX().init());
  report("Encoder X init", encoderX().init());
  report("Motor Y init", motorY().init());
  report("Encoder Y init", encoderY().init());

  static GPIO led{STATUS_LED, GPIO::Mode::Output};
  led.init();
  // Y waits until X has finished calibrating (~2.5 s) so both motors never
  // pull calibration current at once.
  // Y's sweep_sign is -1: its encoder counts the opposite way to X's, so
  // without it the two shafts swing in opposite directions.
  static SweepTestTaskConfig sweep_x{&motorX(), &encoderX(), &led, "Sweep X",
                                     0, 1.0f};
  static SweepTestTaskConfig sweep_y{&motorY(), &encoderY(), nullptr,
                                     "Sweep Y", 3000, -1.0f};
  createSweepTestTask(&sweep_x);
  createSweepTestTask(&sweep_y);

#elif GIMBAL_TEST_NUMBER == 6
  // ---- Test 6: ADCS SPI only. Polls the F446 bridge every 10 ms ----
  // A2/D13/D12/D11 = PA4 CS, PA5 SCK, PA6 MISO, PA7 MOSI. No LD2: PA5 is SCK.
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{PA6, PA7, PA5, PA4};
  createAdcsTask(&adcs, &adcs_queue);
  // ponytail: prints from the default task; floats as x1000 ints because
  // nano.specs has no %f.
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    ADCSsample s;
    if (!adcs.latest(s)) {
      const uint8_t *raw = reinterpret_cast<const uint8_t *>(&adcs.last_raw);
      printf(
          "ADCS no valid frame  ok %lu  bad %lu (stale %lu, spi fail %lu)  raw",
          static_cast<unsigned long>(adcs.ok),
          static_cast<unsigned long>(adcs.bad),
          static_cast<unsigned long>(adcs.stale),
          static_cast<unsigned long>(adcs.spi_fail));
      for (size_t i = 0; i < sizeof adcs.last_raw; ++i) {
        printf(" %02X", raw[i]);
      }
      printf("\n");
      continue;
    }
    printf(
        "ADCS t %lu ms  q %d %d %d %d  gyro %d %d %d (x1000)  ok %lu  bad %lu "
        "(stale %lu)\n",
        static_cast<unsigned long>(s.timestamp),
        static_cast<int>(s.quaternion[0] * 1000),
        static_cast<int>(s.quaternion[1] * 1000),
        static_cast<int>(s.quaternion[2] * 1000),
        static_cast<int>(s.quaternion[3] * 1000),
        static_cast<int>(s.gyro[0] * 1000), static_cast<int>(s.gyro[1] * 1000),
        static_cast<int>(s.gyro[2] * 1000), static_cast<unsigned long>(adcs.ok),
        static_cast<unsigned long>(adcs.bad),
        static_cast<unsigned long>(adcs.stale));
  }

#elif GIMBAL_TEST_NUMBER == 7
  // ---- Test 7: cube reaction, open loop, no encoders ----
  // ADCS attitude -> MotorControllerTask -> gimbal::target_rad (-roll, -pitch)
  // -> each motor's field. The rotor follows the field like a stepper.
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{PA6, PA7, PA5, PA4};
  createAdcsTask(&adcs, &adcs_queue);
  createMotorControllerTask(&adcs, &adcs_queue);

  ServoMotor *motors[gimbal::kAxisCount] = {&motorX(), &motorY()};
  bool up[gimbal::kAxisCount];
  report("Motor X init", up[0] = motors[0]->init());
  report("Motor Y init", up[1] = motors[1]->init());
  for (int i = 0; i < gimbal::kAxisCount; ++i) {
    if (up[i]) {
      motors[i]->enable();
    }
  }

  // Use Test 4's GimbalAxis path once both encoders answer.
  constexpr int kPolePairs = 7;       // 2804 motor
  constexpr float kVolts = 1.0f;      // same as Test 3 (~0.4 A peak)
  constexpr float kLimitRad = 0.785f; // +/-45 deg mechanical
  constexpr float kStepRad = 0.02f;   // field slew per 1 ms tick (20 rad/s el)
  constexpr float kRadToDeg = 57.2958f;
  float field[gimbal::kAxisCount] = {0.0f, 0.0f}; // electrical, unwrapped
  for (uint32_t n = 0;; ++n) {
    vTaskDelay(1);
    for (int i = 0; i < gimbal::kAxisCount; ++i) {
      if (!up[i]) {
        continue;
      }
      // X follows -roll (target_rad[0]), Y follows -pitch (target_rad[1]).
      float target = gimbal::target_rad[i].load();
      target = target > kLimitRad ? kLimitRad
                                  : (target < -kLimitRad ? -kLimitRad : target);
      float step = target * kPolePairs - field[i];
      step = step > kStepRad ? kStepRad : (step < -kStepRad ? -kStepRad : step);
      field[i] += step;
      motors[i]->setPhaseVoltage(0.0f, kVolts, field[i]);
    }
    if (n % 1000 == 0) {
      printf("target X %d Y %d deg  field X %d Y %d deg mech  ok %lu  bad %lu "
             "(stale %lu)\n",
             static_cast<int>(gimbal::target_rad[0].load() * kRadToDeg),
             static_cast<int>(gimbal::target_rad[1].load() * kRadToDeg),
             static_cast<int>(field[0] / kPolePairs * kRadToDeg),
             static_cast<int>(field[1] / kPolePairs * kRadToDeg),
             static_cast<unsigned long>(adcs.ok),
             static_cast<unsigned long>(adcs.bad),
             static_cast<unsigned long>(adcs.stale));
    }
  }

#elif GIMBAL_TEST_NUMBER == 9
  // ---- Test 9: INA226 power monitor on I2C3 ----
  // 0.02 ohm shunt: 81.92 mV full scale caps the range at 4.096 A.
  static Ina226 ina{INA226_SDA, INA226_SCL};
  bool up = ina.init(0.02f, 4.0f);
  report("INA226 init", up);
  // ponytail: prints from the default task; values as mV/uV/mA/mW ints
  // because nano.specs has no %f.
  //
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    Ina226Sample s;
    if (!up || !ina.read(s)) {
      printf("INA226 read failed\n");
      continue;
    }
    printf("bus %d mV  shunt %d uV  current %d mA  power %d mW\n",
           static_cast<int>(s.bus_v * 1000), static_cast<int>(s.shunt_v * 1e6f),
           static_cast<int>(s.current_a * 1000),
           static_cast<int>(s.power_w * 1000));
  }

#elif GIMBAL_TEST_NUMBER == 10
  // ---- Test 10: W25Q128 flash + littlefs console ----
  static W25Q128 flash{FLASH_MISO, FLASH_MOSI, FLASH_SCK, FLASH_CS};
  createFlashConsoleTask(&flash);
  createWriteToFlashTask();

#elif GIMBAL_TEST_NUMBER == 11
  // ---- Test 11: 1-axis gimbal control loop (both motors on one shaft) ----
  // No calibration at boot: fill in the constants at the top of
  // App/tasks/Src/GimbalControlTask.cpp (its setup mode measures them).
  // Init here, before the tasks run, so no two tasks claim pins at once.
  report("Motor X init", motorX().init());
  report("Encoder X init", encoderX().init());
  report("Motor Y init", motorY().init());
  report("Encoder Y init", encoderY().init());
  // adcs = nullptr: manual (`t <deg>`) only until the ADCS link is on the PCB
  static GimbalControlConfig gimbal_ctl{&motorX(), &encoderX(), &motorY(),
                                        &encoderY(), nullptr};
  createGimbalControlTasks(&gimbal_ctl);

#else
  // ---- Flight ----
  // static: tasks read these after app_main returns
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{PA6, PA7, PA5, PA4};

  //   startGimbalAxes(GimbalAxis::Mode::Correct);
  //   createCanTask();
  //   createWriteToFlashTask();
  //   createAdcsTask(&adcs, &adcs_queue);
  //   createMotorControllerTask(&adcs, &adcs_queue);
  //   createReadFromCameraTask();
#endif
}
