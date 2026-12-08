#ifndef WRITE_TO_FLASH_TASK_H
#define WRITE_TO_FLASH_TASK_H

#include "FreeRTOS.h"
#include "ImageLink.h"
#include "flash.h"
#include "task.h"


bool initializeFlash(W25Q128 &flash);

// Inits `flash`, mounts littlefs and saves each image from `link` (see
// image_link()) as imgNNNN.jpg. Don't also run the test 10 console: both
// would mount. `flash` must outlive the task. Returns the handle, or nullptr.
TaskHandle_t createWriteToFlashTask(W25Q128 *flash, ImageLink *link);

// Test 10: inits `flash`, mounts littlefs on it and runs a serial console to
// list, write, dump and delete files and to wipe the chip. `flash` must
// outlive the task. Type h for the commands.
TaskHandle_t createFlashConsoleTask(W25Q128 *flash);

#endif /* WRITE_TO_FLASH_TASK_H */
