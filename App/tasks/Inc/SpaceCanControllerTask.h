#ifndef SPACE_CAN_CONTROLLER_TASK_H
#define SPACE_CAN_CONTROLLER_TASK_H

#include "FreeRTOS.h"
#include "queue.h"
#include "task.h"

// Answers the OBC on SpaceCAN. `hk_queue` holds the latest HouseKeepingData
// (from createHousekeepingTask). Returns the handle, or nullptr.
TaskHandle_t createSpaceCanControllerTask(QueueHandle_t hk_queue);

#endif /* SPACE_CAN_CONTROLLER_TASK_H */
