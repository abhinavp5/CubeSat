#ifndef WRITE_TO_FLASH_TASK_H
#define WRITE_TO_FLASH_TASK_H

#include "FreeRTOS.h"
#include "flash.h"
#include "task.h"

// Creates the task and returns its handle, or nullptr if creation failed
TaskHandle_t createWriteToFlashTask();

// Test 10: inits `flash`, mounts littlefs on it and runs a serial console to
// list, write, dump and delete files and to wipe the chip. `flash` must
// outlive the task. Type h for the commands.
TaskHandle_t createFlashConsoleTask(W25Q128 *flash);

#endif /* WRITE_TO_FLASH_TASK_H */
