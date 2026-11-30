#ifndef READ_FROM_CAMERA_TASK_H
#define READ_FROM_CAMERA_TASK_H

#include "FreeRTOS.h"
#include "ImageLink.h"
#include "task.h"

// Receives JPEGs from the CM4 (SPI2 slave) and hands them to the flash task
// through `link` (from image_link()). Returns the handle, or nullptr.
TaskHandle_t createReadFromCameraTask(ImageLink *link);

#endif /* READ_FROM_CAMERA_TASK_H */
