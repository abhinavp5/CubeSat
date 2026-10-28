#include "GimbalTestTasks.h"
#include "DebugUart.h"
#include "GimbalAxis.h"
#include "GimbalShared.h"
#include "TaskCommon.h"
#include <atomic>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

constexpr float kRadToDeg = 57.2957795f;
constexpr float kDegToRad = 0.0174532925f;

// Test 2 commands, set by the console, used by the open-loop task
std::atomic<float> ol_velocity{0.0f}; // mechanical rad/s
std::atomic<float> ol_volts{1.0f};    // ~0.4 A peak on the 2804
constexpr float kMaxTestVolts = 2.0f; // Test 2 limit for `u` (~0.8 A peak)
constexpr int kPolePairs = 7;         // 2804 motor

// Spin the field of one motor at `velocity` (MECHANICAL rad/s). `angle` is
// that motor's field angle (electrical), kept between calls.
void spinOpenLoop(ServoMotor &motor, float &angle, float velocity, float volts,
                  float dt) {
  constexpr float kTwoPi = 6.28318531f;
  angle = fmodf(angle + velocity * kPolePairs * dt, kTwoPi);
  motor.setPhaseVoltage(0.0f, volts, angle);
}

// The project's printf (newlib-nano) can't print floats, so format them here.
// Returns `buf`, e.g. "-12.34".
const char *fmt(char *buf, size_t n, float v, int decimals = 2) {
  long scale = 1;
  for (int d = 0; d < decimals; ++d) {
    scale *= 10;
  }
  const long x = lroundf(fabsf(v) * scale);
  const char *sign = (v < 0.0f && x != 0) ? "-" : "";
  if (decimals == 0) {
    snprintf(buf, n, "%s%ld", sign, x);
  } else {
    snprintf(buf, n, "%s%ld.%0*ld", sign, x / scale, decimals, x % scale);
  }
  return buf;
}

const char *modeName(uint8_t m) {
  switch (m) {
  case 0:
    return "OpenLoop";
  case 1:
    return "Monitor";
  case 2:
    return "Correct";
  default:
    return "?";
  }
}

// ---------------------------------------------------------------- Test 1 --
void encoderTestTask(void *argument) {
  const EncoderTestTaskConfig &cfg =
      *static_cast<EncoderTestTaskConfig *>(argument);
  gimbal::AxisStatus &st = gimbal::status[cfg.axis_index];

  while (!cfg.encoder->start()) {
    printf("[%s] encoder did not start, retrying\n", cfg.name);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  EncoderSample s;
  while (1) {
    if (!cfg.encoder->read(s, pdMS_TO_TICKS(50))) {
      st.i2c_errors.store(cfg.encoder->errors());
      cfg.encoder->restart();
      continue;
    }
    st.angle_rad.store(s.radians());
    st.raw.store(s.angle);
    st.enc_status.store(s.status);
    st.magnet_ok.store(s.magnet_ok);
    st.samples.fetch_add(1);
    vTaskDelay(pdMS_TO_TICKS(5)); // 200 Hz is plenty for printing
  }
}

// ---------------------------------------------------------------- Test 2 --
void openLoopTestTask(void *argument) {
  const OpenLoopTestTaskConfig &cfg =
      *static_cast<OpenLoopTestTaskConfig *>(argument);
  if (cfg.motor_x) {
    cfg.motor_x->enable();
  }
  if (cfg.motor_y) {
    cfg.motor_y->enable();
  }
  float angle_x = 0.0f; // field angles (electrical)
  float angle_y = 0.0f;
  TickType_t last = xTaskGetTickCount();
  while (1) {
    vTaskDelay(1); // ~1 kHz
    const TickType_t now = xTaskGetTickCount();
    const float dt = static_cast<float>(now - last) / configTICK_RATE_HZ;
    last = now;
    const float v = ol_velocity.load();
    const float u = ol_volts.load();
    if (cfg.motor_x) {
      spinOpenLoop(*cfg.motor_x, angle_x, v, u, dt);
    }
    if (cfg.motor_y) {
      spinOpenLoop(*cfg.motor_y, angle_y, v, u, dt);
    }
  }
}

// --------------------------------------------------------------- Console --
void printHelp(int test) {
  printf("\n=== Gimbal Test %d ===\n", test);
  if (test == 1) {
    printf("Prints both encoders 5x per second. Turn the shafts by hand.\n");
  } else if (test == 2) {
    printf("v <rad/s>  spin speed (6.28 = 1 rev/s, negative = reverse)\n");
    printf("u <volts>  field strength (default 1.0, max %d)\n",
           static_cast<int>(kMaxTestVolts));
    printf("s          stop (speed 0)\n");
  } else {
    printf("x / y      choose the axis the next commands apply to\n");
    printf("t <deg>    target angle for that axis\n");
    printf("m <0|1|2>  mode: 0 OpenLoop, 1 Monitor, 2 Correct\n");
    printf("z          make the current position 0 deg\n");
    printf("l          start/stop fast log (50 Hz CSV) for step response\n");
  }
  printf("q          pause/resume status printing\n");
  printf("h          this help\n\n");
}

void handleLine(int test, char *line, int &axis, bool &fast_log, bool &quiet) {
  // skip leading spaces
  while (*line == ' ') {
    ++line;
  }
  const char cmd = line[0];
  const char *arg = line + 1;
  char b1[16];

  switch (cmd) {
  case '\0':
    return;
  case 'h':
    printHelp(test);
    return;
  case 'q':
    quiet = !quiet;
    return;
  default:
    break;
  }

  if (test == 2) {
    if (cmd == 'v') {
      ol_velocity.store(strtof(arg, nullptr));
      printf("velocity = %s rad/s\n", fmt(b1, sizeof b1, ol_velocity.load()));
      return;
    }
    if (cmd == 'u') {
      float u = strtof(arg, nullptr);
      if (u < 0.0f) {
        u = 0.0f;
      }
      if (u > kMaxTestVolts) {
        u = kMaxTestVolts;
      }
      ol_volts.store(u);
      printf("volts = %s V\n", fmt(b1, sizeof b1, u));
      return;
    }
    if (cmd == 's') {
      ol_velocity.store(0.0f);
      printf("stopped\n");
      return;
    }
  }

  if (test == 3) {
    if (cmd == 'x' || cmd == 'y') {
      axis = (cmd == 'x') ? gimbal::kAxisX : gimbal::kAxisY;
      printf("axis %c selected\n", cmd == 'x' ? 'X' : 'Y');
      return;
    }
    if (cmd == 't') {
      // Accept 0..360 as well as -180..180
      float deg = strtof(arg, nullptr);
      if (deg > 180.0f) {
        deg -= 360.0f;
      }
      gimbal::target_rad[axis].store(deg * kDegToRad);
      printf("axis %c target = %s deg\n", axis == 0 ? 'X' : 'Y',
             fmt(b1, sizeof b1, deg));
      return;
    }
    if (cmd == 'm') {
      const long m = strtol(arg, nullptr, 10);
      if (m >= 0 && m <= 2) {
        gimbal::mode_request[axis].store(static_cast<uint8_t>(m));
        printf("axis %c mode = %s\n", axis == 0 ? 'X' : 'Y',
               modeName(static_cast<uint8_t>(m)));
      }
      return;
    }
    if (cmd == 'z') {
      gimbal::zero_request[axis].store(true);
      printf("axis %c: current position is now 0 deg\n", axis == 0 ? 'X' : 'Y');
      return;
    }
    if (cmd == 'l') {
      fast_log = !fast_log;
      if (fast_log) {
        printf("LOG,ms,axis,target_deg,angle_deg\n");
      }
      return;
    }
  }
  printf("unknown command (h for help)\n");
}

void printStatus(int test) {
  char b1[16], b2[16], b3[16];
  if (test == 1) {
    for (int i = 0; i < gimbal::kAxisCount; ++i) {
      const gimbal::AxisStatus &st = gimbal::status[i];
      const uint8_t s = st.enc_status.load();
      printf("%c: %s deg  raw %4u  magnet %s%s%s  frames %lu  i2c errs %lu%s",
             i == 0 ? 'X' : 'Y',
             fmt(b1, sizeof b1, st.angle_rad.load() * kRadToDeg), st.raw.load(),
             (s & 0x20) ? "yes" : "NO", (s & 0x10) ? " (too weak)" : "",
             (s & 0x08) ? " (too strong)" : "",
             static_cast<unsigned long>(st.samples.load()),
             static_cast<unsigned long>(st.i2c_errors.load()),
             i == 0 ? "  |  " : "\n");
    }
  } else if (test == 2) {
    printf("velocity %s rad/s (%s rev/s)  volts %s V\n",
           fmt(b1, sizeof b1, ol_velocity.load()),
           fmt(b2, sizeof b2, ol_velocity.load() / 6.28318531f),
           fmt(b3, sizeof b3, ol_volts.load()));
  } else {
    for (int i = 0; i < gimbal::kAxisCount; ++i) {
      const gimbal::AxisStatus &st = gimbal::status[i];
      if (!st.calibrated.load()) {
        printf("%c: not calibrated%s", i == 0 ? 'X' : 'Y',
               i == 0 ? "  |  " : "\n");
        continue;
      }
      printf("%c: %s  target %s  angle %s  err %s deg  slips %lu%s%s%s",
             i == 0 ? 'X' : 'Y', modeName(st.mode.load()),
             fmt(b1, sizeof b1, gimbal::target_rad[i].load() * kRadToDeg),
             fmt(b2, sizeof b2, st.angle_rad.load() * kRadToDeg),
             fmt(b3, sizeof b3, st.error_rad.load() * kRadToDeg),
             static_cast<unsigned long>(st.slips.load()),
             st.slipped.load() ? " SLIPPED" : "",
             st.magnet_ok.load() ? "" : " NO MAGNET", i == 0 ? "  |  " : "\n");
    }
  }
}

void consoleTask(void *argument) {
  const ConsoleTaskConfig &cfg = *static_cast<ConsoleTaskConfig *>(argument);
  const int test = cfg.test_number;
  printHelp(test);

  char line[32];
  size_t len = 0;
  int axis = gimbal::kAxisX;
  bool fast_log = false;
  bool quiet = false;
  TickType_t next_status = xTaskGetTickCount();
  TickType_t next_log = next_status;

  while (1) {
    char c;
    if (debug_uart_getc(c, pdMS_TO_TICKS(5))) {
      if (c == '\r' || c == '\n') {
        if (len > 0) {
          printf("\n");
          line[len] = '\0';
          handleLine(test, line, axis, fast_log, quiet);
          len = 0;
        }
      } else if (c == '\b' || c == 0x7F) { // backspace
        if (len > 0) {
          --len;
          printf("\b \b");
          fflush(stdout);
        }
      } else if (len < sizeof(line) - 1) {
        line[len++] = c;
        printf("%c", c); // echo what you type
        fflush(stdout);
      }
    }

    const TickType_t now = xTaskGetTickCount();
    if (fast_log && test == 3 && now >= next_log) {
      next_log = now + pdMS_TO_TICKS(20); // 50 Hz
      char b1[16], b2[16];
      const gimbal::AxisStatus &st = gimbal::status[axis];
      printf("LOG,%lu,%c,%s,%s\n", static_cast<unsigned long>(now),
             axis == 0 ? 'X' : 'Y',
             fmt(b1, sizeof b1, gimbal::target_rad[axis].load() * kRadToDeg),
             fmt(b2, sizeof b2, st.angle_rad.load() * kRadToDeg));
    } else if (!fast_log && now >= next_status) {
      next_status = now + pdMS_TO_TICKS(1000); // 1hz - change to adjust display speed 
      if (cfg.led) {
        cfg.led->toggle(); // "firmware is running" blink
      }
      if (!quiet && len == 0) { // don't print over a half-typed command
        printStatus(test);
      }
    }
  }
}

} // namespace

TaskHandle_t createEncoderTestTask(EncoderTestTaskConfig *config) {
  TaskHandle_t handle = nullptr;
  xTaskCreate(encoderTestTask, config->name, 512, config,
              tasks::DEFAULT_PRIORITY + 2, &handle);
  return handle;
}

TaskHandle_t createOpenLoopTestTask(OpenLoopTestTaskConfig *config) {
  TaskHandle_t handle = nullptr;
  xTaskCreate(openLoopTestTask, "Open Loop Test", 512, config,
              tasks::DEFAULT_PRIORITY + 2, &handle);
  return handle;
}

TaskHandle_t createConsoleTask(ConsoleTaskConfig *config) {
  TaskHandle_t handle = nullptr;
  // 1024 words: printf + snprintf
  xTaskCreate(consoleTask, "Console", 1024, config, tasks::DEFAULT_PRIORITY + 1,
              &handle);
  return handle;
}
