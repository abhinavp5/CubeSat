#include "bench_tests.h"

#include "AdcsTask.h"
#include "GPIODriver.h"
#include "GimbalControlTask.h"
#include "GimbalShared.h"
#include "GimbalTestTasks.h"
#include "ReadFromCameraTask.h"
#include "TaskCommon.h"
#include "WriteToFlashTask.h"
#include "adcs.h"
#include "board_pins.h"
#include "gimbal_hw.h"
#include "ina226.h"
#include "pindef.h"
#include <stdint.h>
#include <stdio.h>

// Selected with -DGIMBAL_TEST_NUMBER=N at configure time. The other branches
// are compiled out of this image.
void run_bench_test() {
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
  // Motor Y stays off: both motors turn the same shaft
  static OpenLoopTestTaskConfig open_loop{&motorX(), nullptr};
  createOpenLoopTestTask(&open_loop);
  static ConsoleTaskConfig console{3, nullptr};
  createConsoleTask(&console);

#elif GIMBAL_TEST_NUMBER == 4
  // ---- Test 4: 1-axis gimbal, angles typed over serial (`t <deg>`) ----
  startGimbal(nullptr);

#elif GIMBAL_TEST_NUMBER == 5
  // ---- Test 5: sweep motor X between 0 and 180 deg ----
  // Prints progress; the LED shows status (blink codes in GimbalTestTasks.cpp).
  // One motor only: both turn the same shaft, so two sweeps would fight. To
  // test Y use motorY()/encoderY().
  static GPIO led{STATUS_LED, GPIO::Mode::Output};
  led.init();
  static SweepTestTaskConfig sweep{&motorX(), &encoderX(), &led};
  createSweepTestTask(&sweep);

#elif GIMBAL_TEST_NUMBER == 6
  // ---- Test 6: ADCS SPI only. Polls the F446 bridge every 10 ms ----
  // NUCLEO: A2/D13/D11 = PA4 CS, PA5 SCK, PA7 MOSI. MISO (PA6) is not wired:
  // the ADCS only sends. No LD2: PA5 is SCK.
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{ADCS_MISO, ADCS_MOSI, ADCS_SCK, ADCS_CS};
  createAdcsTask(&adcs, &adcs_queue);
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
  // ---- Test 7: 1-axis gimbal following the ADCS, as in flight ----
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static Adcs adcs{ADCS_MISO, ADCS_MOSI, ADCS_SCK, ADCS_CS};
  startGimbal(&adcs);
  createAdcsTask(&adcs, &adcs_queue);
  // Print below the control loop: on the NUCLEO printf busy-waits on the UART,
  // which at this task's priority would freeze the motors for each line.
  vTaskPrioritySet(nullptr, tasks::DEFAULT_PRIORITY);
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
    const GimbalStatus g = gimbal_status();
    printf("gimbal state %u at %d deg %s  adcs ok %lu  bad %lu (stale %lu)\n",
           g.state, static_cast<int>(g.angle_deg), g.reason,
           static_cast<unsigned long>(adcs.ok),
           static_cast<unsigned long>(adcs.bad),
           static_cast<unsigned long>(adcs.stale));
  }

#elif GIMBAL_TEST_NUMBER == 9
  // ---- Test 9: INA226 power monitor on I2C3 ----
  // 0.02 ohm shunt: 81.92 mV full scale caps the range at 4.096 A.
  static Ina226 ina{INA226_SDA, INA226_SCL};
  bool up = ina.init(0.02f, 4.0f);
  report("INA226 init", up);
  // ponytail: prints from the default task; values as mV/uV/mA/mW ints
  // because nano.specs has no %f.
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

#elif GIMBAL_TEST_NUMBER == 11
  // ---- Test 11: SPI2 JPEG from the CM4 (slave). UART dump is inside the task
  // ----
  void createSpi2ImageTestTask();
  createSpi2ImageTestTask();

#elif GIMBAL_TEST_NUMBER == 12
  // ---- Test 12: CM4 JPEGs over SPI2 saved to flash as imgNNNN.jpg ----
  // Flight's camera + flash tasks without the rest. Check the files with
  // test 10 afterwards (they survive reflashing).
  static W25Q128 flash{FLASH_MISO, FLASH_MOSI, FLASH_SCK, FLASH_CS};
  ImageLink *images = image_link();
  createReadFromCameraTask(images);
  createWriteToFlashTask(&flash, images);

#else
  printf("bench test %d is not implemented\n", GIMBAL_TEST_NUMBER);
  for (;;) {
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
#endif
}
