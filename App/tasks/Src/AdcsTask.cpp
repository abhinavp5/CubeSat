#include "AdcsTask.h"
#include "FreeRTOS.h"
#include "TaskCommon.h"
#include "adcs.h"
#include "configs.h"
#include <stdio.h>

namespace {
void adcsTask(void *argument) {
  config::adcs task_config = *static_cast<config::adcs *>(argument);
  while (!task_config.adcs->init(*(task_config.queue))) {
    printf("ADCS SPI init FAILED (pins taken or DMA setup?), retrying in 3 s\n");
    vTaskDelay(pdMS_TO_TICKS(3000));
  }

  while (1) {
    task_config.adcs->poll(); // read one packet, publish it to the queue
    vTaskDelay(pdMS_TO_TICKS(10));
  }
}
} // namespace

TaskHandle_t createAdcsTask(Adcs *adcs, QueueHandle_t *queue) {
  TaskHandle_t handle = nullptr;
  // static: the task reads it after this function has returned
  static config::adcs task_config{adcs, queue};

  xTaskCreate(adcsTask, "Adcs Spi Task", 512, &task_config,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
