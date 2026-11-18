#include "SpaceCanControllerTask.h"
#include "SpaceCan.h"
#include "SpaceCanConfig.h"
#include "TaskCommon.h"
#include "pindef.h"

namespace {
void spaceCanControllerTask(void *) {
  SpaceCan space_can = SpaceCan(PD0, PD1, PB12, PB13, 0x05);
  if (!space_can.init(1000000)) {
    vTaskDelete(NULL);
  };
  if (space_can.start() != 0) {
    vTaskDelete(NULL);
  }

  while (1) {
    // Check if a frame is ready, from the ISR
    CanMsg msg{};
    if (space_can.read(&msg, pdMS_TO_TICKS(100))) {
      space_can.handleMessage(&msg);
    }
    // Switch from Nominal --> Redundant Bus if a heartbeat is not detected
    if (space_can.get_missed_heartbeat() >= SpaceCan::MAX_MISSED_HEARTBEATS) {
      space_can.switchBus();
    }
  }
  vTaskDelete(NULL);
}
} // namespace

TaskHandle_t createSpaceCanControllerTask() {
  TaskHandle_t handle = nullptr;
  xTaskCreate(spaceCanControllerTask, "Space CAN Controller Task", 512, nullptr,
              tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}
