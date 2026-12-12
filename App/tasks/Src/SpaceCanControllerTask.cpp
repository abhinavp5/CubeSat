#include "SpaceCanControllerTask.h"
#include "SpaceCan.h"
#include "SpaceCanConfig.h"
#include "TaskCommon.h"
#include "pindef.h"
#include <stdio.h>

namespace {
void spaceCanControllerTask(void *arg) {
  QueueHandle_t hk_queue = static_cast<QueueHandle_t>(arg);
  // Nominal is FDCAN2 (PB12/PB13). Redundant is FDCAN1 (PD0/PD1).
  SpaceCan space_can = SpaceCan(PB12, PB13, PD0, PD1);
  if (!space_can.init(1000000)) {
    printf("CAN init FAILED (pins taken or PCLK1 not 16 MHz), task stopped\n");
    vTaskDelete(NULL);
  }
  if (space_can.start() != 0) {
    printf("CAN start FAILED, task stopped\n");
    vTaskDelete(NULL);
  }
  printf("CAN up on the nominal bus\n");

  while (1) {
    // Check if a frame is ready, from the ISR
    CanMsg msg{};
    if (space_can.read(&msg, pdMS_TO_TICKS(100))) {
      space_can.handleMessage(&msg);
    }
    // Only this task touches space_can, so housekeeping comes in by queue
    HouseKeepingData hk;
    if (xQueueReceive(hk_queue, &hk, 0) == pdTRUE) {
      space_can.setHousekeeping(hk);
    }
    // Switch from Nominal --> Redundant Bus if a heartbeat is not detected
    if (space_can.get_missed_heartbeat() >= SpaceCan::MAX_MISSED_HEARTBEATS) {
      const bool ok = space_can.switchBus();
      printf("CAN no heartbeat for 5 s, switching to the %s bus%s\n",
             space_can.onRedundantBus() ? "redundant" : "nominal",
             ok ? "" : ": FAILED");
    }
  }
  vTaskDelete(NULL);
}
} // namespace

TaskHandle_t createSpaceCanControllerTask(QueueHandle_t hk_queue) {
  if (hk_queue == nullptr) {
    return nullptr;
  }
  TaskHandle_t handle = nullptr;
  // 768 words: calls printf
  xTaskCreate(spaceCanControllerTask, "Space CAN Controller Task", 768,
              hk_queue, tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}
