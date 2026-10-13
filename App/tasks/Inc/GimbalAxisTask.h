#ifndef GIMBAL_AXIS_TASK_H
#define GIMBAL_AXIS_TASK_H

#include "Encoder.h"
#include "FreeRTOS.h"
#include "GimbalAxis.h"
#include "task.h"

// One task per gimbal axis. It calibrates the axis, then runs it: wait for
// an encoder frame, take the latest target from gimbal::target_rad, update.
// This same task is used for Test 3 and for flight; only where the target
// comes from changes.
struct GimbalAxisTaskConfig {
  const char *name;
  int axis_index; // gimbal::kAxisX or gimbal::kAxisY
  GimbalAxis *axis;
  Encoder *encoder;
  GimbalAxis::Mode start_mode;
};

// `config` must stay alive forever (make it static).
TaskHandle_t createGimbalAxisTask(GimbalAxisTaskConfig *config);

#endif /* GIMBAL_AXIS_TASK_H */
