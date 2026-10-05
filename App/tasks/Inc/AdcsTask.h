#ifndef ADCS_TASK_H
#define ADCS_TASK_H

#include "FreeRTOS.h"
#include "adcs.h"
#include "configs.h"
#include "task.h"

// Creates the task and returns its handle, or nullptr if creation failed
TaskHandle_t createAdcsTask(Adcs *adcs, QueueHandle_t *adcs_queue);

#endif /* ADCS_TASK_H */
