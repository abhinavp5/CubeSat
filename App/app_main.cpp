#include "app_main.h"

#include "AdcsTask.h"
#include "HousekeepingPacket.h"
#include "HousekeepingTask.h"
#include "ReadFromCameraTask.h"
#include "SpaceCanControllerTask.h"
#include "UsbSerial.h"
#include "WriteToFlashTask.h"
#include "adcs.h"
#include "gimbal_hw.h"
#include "board_pins.h"
#include "pindef.h"
#include "test_config.h"
#include <stdio.h>

#if GIMBAL_TEST_NUMBER != 0
#include "bench_tests.h"
#endif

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

#if GIMBAL_TEST_NUMBER != 0
  run_bench_test();
#else
  // ---- Flight ----
  // static: tasks read these after app_main returns
  static QueueHandle_t adcs_queue = xQueueCreate(1, sizeof(ADCSsample));
  static QueueHandle_t hk_queue = xQueueCreate(1, sizeof(HouseKeepingData));
  static Adcs adcs{ADCS_MISO, ADCS_MOSI, ADCS_SCK, ADCS_CS};
  static W25Q128 flash{FLASH_MISO, FLASH_MOSI, FLASH_SCK, FLASH_CS};
  ImageLink *images = image_link();

  startGimbal(&adcs);
  report("ADCS task", createAdcsTask(&adcs, &adcs_queue) != nullptr);
  report("Camera task", createReadFromCameraTask(images) != nullptr);
  report("Flash task",
         createWriteToFlashTask(&flash, images, &adcs) != nullptr);
  report("CAN task", createSpaceCanControllerTask(hk_queue) != nullptr);
  report("Housekeeping task",
         createHousekeepingTask(&adcs, hk_queue) != nullptr);
#endif
}
