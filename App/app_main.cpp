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
