#include "GimbalAxisTask.h"
#include "GimbalShared.h"
#include "TaskCommon.h"
#include <stdio.h>

namespace {

void publish(gimbal::AxisStatus &st, const GimbalAxis &axis,
             const EncoderSample &s) {
  st.angle_rad.store(axis.angle());
  st.error_rad.store(axis.error());
  st.raw.store(s.angle);
  st.enc_status.store(s.status);
  st.magnet_ok.store(s.magnet_ok);
  st.slipped.store(axis.slipped());
  st.slips.store(axis.slipCount());
  st.mode.store(static_cast<uint8_t>(axis.mode()));
  st.samples.fetch_add(1);
}

void gimbalAxisTask(void *argument) {
  const GimbalAxisTaskConfig &cfg =
      *static_cast<GimbalAxisTaskConfig *>(argument);
  GimbalAxis &axis = *cfg.axis;
  Encoder &encoder = *cfg.encoder;
  gimbal::AxisStatus &st = gimbal::status[cfg.axis_index];
  const int i = cfg.axis_index;

  axis.setMode(cfg.start_mode);
  st.mode.store(static_cast<uint8_t>(cfg.start_mode));

  // Calibrate. Must happen in this task: the encoder notifies the task that
  // started it.
  while (!axis.start()) {
    printf("[%s] start failed: %s. Retrying in 3 s\n", cfg.name,
           axis.startError());
    vTaskDelay(pdMS_TO_TICKS(3000));
  }
  st.calibrated.store(true);
  printf("[%s] calibrated\n", cfg.name);

  EncoderSample sample;
  int misses = 0;
  while (1) {
    // Apply console requests
    const uint8_t m = gimbal::mode_request[i].exchange(0xFF);
    if (m <= static_cast<uint8_t>(GimbalAxis::Mode::Correct)) {
      axis.setMode(static_cast<GimbalAxis::Mode>(m));
    }
    if (gimbal::zero_request[i].exchange(false)) {
      // The current position (latest encoder reading) becomes 0
      axis.setZero(sample.radians());
      gimbal::target_rad[i].store(0.0f);
    }

    if (!encoder.read(sample, pdMS_TO_TICKS(20))) {
      // Timeout or I2C error: restart the encoder stream. The motor keeps
      // holding its last field meanwhile.
      st.i2c_errors.store(encoder.errors());
      if (++misses >= 3) {
        encoder.restart();
        misses = 0;
      }
      continue;
    }
    misses = 0;

    axis.setTarget(gimbal::target_rad[i].load());
    axis.update(sample);
    publish(st, axis, sample);

    // Run at ~1 kHz instead of at every encoder frame (~5 kHz)
    vTaskDelay(1);
  }
}

} // namespace

TaskHandle_t createGimbalAxisTask(GimbalAxisTaskConfig *config) {
  TaskHandle_t handle = nullptr;
  // 768 words: calls printf. Above the console so control is never late.
  xTaskCreate(gimbalAxisTask, config->name, 768, config,
              tasks::DEFAULT_PRIORITY + 2, &handle);
  return handle;
}
