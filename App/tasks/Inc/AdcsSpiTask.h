#ifndef ADCS_SPI_TASK_H
#define ADCS_SPI_TASK_H

#include "FreeRTOS.h"
#include "adcs.h"
#include "task.h"

// Creates the task and returns its handle, or nullptr if creation failed
TaskHandle_t createAdcsSpiTask(Adcs *adcs);

#endif /* ADCS_SPI_TASK_H */
