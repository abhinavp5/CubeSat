#ifndef HOUSEKEEPING_TASK_H
#define HOUSEKEEPING_TASK_H

#include "FreeRTOS.h"
#include "adcs.h"
#include "queue.h"
#include "task.h"

// Once a second, gathers a HouseKeepingData (HousekeepingPacket.h) and
// overwrites it in `hk_queue` (length 1) for the CAN task. Prints a status line
// every 5 s. `adcs` must outlive the task. Call after startGimbal() so the
// INA226 can't take an encoder's I2C bus on the NUCLEO. Returns the handle, or
// nullptr.
TaskHandle_t createHousekeepingTask(const Adcs *adcs, QueueHandle_t hk_queue);

#endif /* HOUSEKEEPING_TASK_H */
