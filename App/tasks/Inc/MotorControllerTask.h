#ifndef MOTOR_CONTROLLER_TASK_H
#define MOTOR_CONTROLLER_TASK_H

#include "FreeRTOS.h"
#include "adcs.h"
#include "queue.h"
#include "task.h"

// Creates the task and returns its handle, or nullptr if creation failed

TaskHandle_t createMotorControllerTask(Adcs *adcs, QueueHandle_t *queue);

#endif /* MOTOR_CONTROLLER_TASK_H */
