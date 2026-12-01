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

// Test 3 commands, set by the console, used by the open-loop task
std::atomic<float> ol_velocity{
    6.28318531f};                     // mechanical rad/s, 1 rev/s until `v`/`s`
std::atomic<float> ol_volts{1.0f};    // ~0.4 A peak on the 2804
constexpr float kMaxTestVolts = 2.0f; // Test 3 limit for `u` (~0.8 A peak)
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

// ---------------------------------------------------------------- Test 2 --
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
    vTaskDelay(pdMS_TO_TICKS(30)); // 200 Hz is plenty for printing
  }
}

// ---------------------------------------------------------------- Test 3 --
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

// ---------------------------------------------------------------- Test 5 --
// Swings one motor between 0 and 180 degrees forever. app_main starts one task
// per axis. No console: each task prints its progress and failure reason over
// serial, prefixed with its name. Only the task given an LED (motor X) blinks:
//   LED solid on     starting up / calibrating (a few seconds)
//   LED toggles      each time the swing changes direction (every 2 s)
//   1 blink, pause   init/start failed (pins, clocks, encoder wiring, magnet)
//   2 blinks, pause  shaft did not move in calibration (power, EN, wiring)
//   3 blinks, pause  shaft moved the wrong distance (pole pairs != 7, encoder)
//   fast blinking    encoder reads failing while running (motor disabled)
// "0 degrees" is wherever the rotor sits once calibration ends; the AS5600 has
// no absolute zero.
namespace sweep {

constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.28318531f;
constexpr float kRadPerCount = kTwoPi / 4096.0f; // AS5600: 4096 counts/rev

// Calibration
constexpr float kAlignV = 2.0f;      // same limit as Test 3 (~0.8 A peak)
constexpr float kRampStepRad = 0.1f; // electrical rad per ramp step
constexpr TickType_t kRampStepTicks = pdMS_TO_TICKS(15);
constexpr TickType_t kSettleTicks = pdMS_TO_TICKS(600);

// Control (starting guesses: tune on the bench)
constexpr float kKp = 2.0f;            // volts per rad of error
constexpr float kKd = 0.06f;           // volts per rad/s, damping
constexpr float kMaxDriveV = 2.0f;     // cap on Uq in this test
constexpr float kSweepRateRadS = 3.14f; // setpoint speed: 180 deg in ~1 s
// Time at each end of the swing, counting the move. Every axis picks its end
// from the shared tick count, so all axes flip direction on the same tick.
// Keep it longer than the move (pi / kSweepRateRadS, ~1 s) or the motor never
// reaches the full 180 deg.
constexpr TickType_t kHalfPeriodTicks = pdMS_TO_TICKS(2000);
constexpr TickType_t kReadTimeout = pdMS_TO_TICKS(20);
constexpr TickType_t kVelWindowTicks = pdMS_TO_TICKS(5) > 0 ? pdMS_TO_TICKS(5)
                                                            : 1;

float wrap2Pi(float x) {
  x = fmodf(x, kTwoPi);
  return x < 0.0f ? x + kTwoPi : x;
}

float wrapPi(float x) { return wrap2Pi(x + kPi) - kPi; }

float clampf(float x, float lo, float hi) {
  return x < lo ? lo : (x > hi ? hi : x);
}

void ledSet(const SweepTestTaskConfig &c, bool on) {
  if (c.led) {
    c.led->write(on);
  }
}

// Stops the motor and blinks `blinks` times, forever
[[noreturn]] void fail(const SweepTestTaskConfig &c, int blinks) {
  c.motor->disable();
  static const char *const kReason[] = {
      "", "init/start or encoder read failed (wiring, I2C, magnet)",
      "shaft did not move in calibration (motor power, EN, phase wiring)",
      "shaft moved the wrong distance (pole pairs, encoder, a missing phase)"};
  printf("[%s] FAILED code %d: %s\n", c.name, blinks,
         blinks >= 1 && blinks <= 3 ? kReason[blinks] : "?");
  for (;;) {
    for (int i = 0; i < blinks; ++i) {
      ledSet(c, true);
      vTaskDelay(pdMS_TO_TICKS(200));
      ledSet(c, false);
      vTaskDelay(pdMS_TO_TICKS(200));
    }
    vTaskDelay(pdMS_TO_TICKS(1200));
  }
}

// The driver keeps one frame until we release it, so after sleeping the first
// read can be old. Reading twice makes the second one current.
bool freshSample(Encoder &enc, EncoderSample &s) {
  return enc.read(s, kReadTimeout) && enc.read(s, kReadTimeout);
}

// Turns 0..4095 readings into a continuous (multi-turn) angle and a filtered
// velocity
struct AngleTracker {
  bool valid = false;
  uint16_t prev_raw = 0;
  int32_t total = 0; // unwrapped counts
  TickType_t vel_tick = 0;
  float vel_ang = 0.0f;
  float vel = 0.0f; // rad/s

  float unwrapped() const { return static_cast<float>(total) * kRadPerCount; }
  float mech() const { return static_cast<float>(prev_raw) * kRadPerCount; }

  void update(uint16_t raw, TickType_t now) {
    if (!valid) {
      prev_raw = raw;
      total = raw;
      resync(now);
      valid = true;
      return;
    }
    // Shortest path between readings, so 4095 -> 1 counts as +2
    int32_t d = static_cast<int32_t>(raw) - static_cast<int32_t>(prev_raw);
    if (d > 2048) {
      d -= 4096;
    } else if (d < -2048) {
      d += 4096;
    }
    total += d;
    prev_raw = raw;

    // Velocity over >= 5 ms, then a light low-pass filter
    const TickType_t dt = now - vel_tick;
    if (dt >= kVelWindowTicks) {
      const float ang = unwrapped();
      const float v = (ang - vel_ang) * static_cast<float>(configTICK_RATE_HZ) /
                      static_cast<float>(dt);
      vel += 0.5f * (v - vel);
      vel_ang = ang;
      vel_tick = now;
    }
  }

  void resync(TickType_t now) {
    vel = 0.0f;
    vel_tick = now;
    vel_ang = unwrapped();
  }
};

struct Calib {
  int dir = 1;          // +1: advancing the field raises the encoder angle
  float zero_el = 0.0f; // electrical angle offset
};

// Returns 0 on success, otherwise a blink code for fail()
int calibrate(const char *name, Encoder &enc, ServoMotor &motor, Calib &cal) {
  EncoderSample s{};

  // 1. Hold a field at electrical angle 0: the rotor magnet snaps to it
  motor.setPhaseVoltage(0.0f, kAlignV, 0.0f); //set these differently to calibrate the motors later (later calibration test...)
  vTaskDelay(kSettleTicks);
  if (!freshSample(enc, s)) {
    return 1;
  }
  const float mech_a = static_cast<float>(s.angle) * kRadPerCount;

  // 2. Rotate the field forward one electrical turn; see which way and how
  //    far the shaft follows
  for (float a = 0.0f; a < kTwoPi; a += kRampStepRad) {
    motor.setPhaseVoltage(0.0f, kAlignV, a);
    vTaskDelay(kRampStepTicks);
  }
  motor.setPhaseVoltage(0.0f, kAlignV, 0.0f); // 2*pi is the same as 0
  vTaskDelay(kSettleTicks);
  if (!freshSample(enc, s)) {
    return 1;
  }
  const float mech_b = static_cast<float>(s.angle) * kRadPerCount;

  const float delta = wrapPi(mech_b - mech_a);
  const float expected = kTwoPi / static_cast<float>(kPolePairs);
  char b1[16], b2[16];
  printf("[%s] calibration: shaft moved %s deg (expected +/-%s)\n", name,
         fmt(b1, sizeof b1, delta * kRadToDeg, 1),
         fmt(b2, sizeof b2, expected * kRadToDeg, 1));
  if (fabsf(delta) < 0.2f) {
    return 2; // shaft barely moved
  }
  if (fabsf(fabsf(delta) - expected) > 0.35f * expected) {
    return 3; // one electrical turn should move the shaft 2*pi/pole_pairs
  }

  cal.dir = delta > 0.0f ? 1 : -1;
  // The rotor now sits at electrical angle 0, so this mechanical angle is the
  // zero
  cal.zero_el = wrap2Pi(static_cast<float>(cal.dir * kPolePairs) * mech_b);
  return 0;
}

} // namespace sweep

void sweepTestTask(void *argument) {
  using namespace sweep;
  const SweepTestTaskConfig &c = *static_cast<SweepTestTaskConfig *>(argument);
  ServoMotor &motor = *c.motor;
  Encoder &enc = *c.encoder;

  ledSet(c, true); // solid on = starting up / calibrating
  if (c.start_delay_ms > 0) {
    vTaskDelay(pdMS_TO_TICKS(c.start_delay_ms));
  }

  if (!motor.init()) {
    printf("[%s] motor init failed\n", c.name);
    fail(c, 1);
  }
  if (!enc.init()) {
    printf("[%s] encoder init failed\n", c.name);
    fail(c, 1);
  }
  // start() records THIS task as the one to notify, so it must run here
  if (!enc.start()) {
    printf("[%s] encoder start failed\n", c.name);
    fail(c, 1);
  }
  motor.enable();

  printf("[%s] calibrating\n", c.name);
  Calib cal;
  if (const int code = calibrate(c.name, enc, motor, cal)) {
    fail(c, code);
  }
  printf("[%s] calibrated, dir %d, sweeping\n", c.name, cal.dir);

  EncoderSample s{};
  AngleTracker trk;
  if (!freshSample(enc, s)) {
    fail(c, 1);
  }
  trk.update(s.angle, xTaskGetTickCount());

  const float home = trk.unwrapped(); // "0 degrees"
  float target = home;                // setpoint, ramped toward goal
  bool far_side = false;              // heading for home + 180 deg
  bool lost = false;
  TickType_t last_tick = xTaskGetTickCount();

  ledSet(c, false); // off = running

  for (;;) {
    if (!enc.read(s, kReadTimeout)) {
      // Stream error or magnet lost: stop driving, restart the encoder
      motor.disable();
      if (c.led) {
        c.led->toggle(); // fast blink while the encoder is down
      }
      vTaskDelay(pdMS_TO_TICKS(50));
      enc.restart();
      lost = true;
      continue;
    }
    const TickType_t now = xTaskGetTickCount();
    if (lost) {
      lost = false;
      motor.enable();
      trk.resync(now);
      last_tick = now;
    }

    trk.update(s.angle, now);

    // Pick the end of the swing from the shared clock, not a per-task timer,
    // so both axes move together however late each finished calibrating
    //wait for both to finish calibrating and then move together
    const bool want_far = ((now / kHalfPeriodTicks) & 1u) != 0;
    if (want_far != far_side) {
      far_side = want_far;
      if (c.led) {
        c.led->toggle(); // changes state each time the swing changes direction
      }
    }
    const float goal = far_side ? home + c.sweep_sign * kPi : home;

    // Ramp the setpoint toward the goal at a fixed speed so the motor follows a
    // smooth path instead of jumping 180 degrees at once
    const TickType_t dt_ticks = now - last_tick;
    if (dt_ticks > 0) {
      const float step = kSweepRateRadS * static_cast<float>(dt_ticks) /
                         static_cast<float>(configTICK_RATE_HZ);
      const float remaining = goal - target;
      if (fabsf(remaining) <= step) {
        target = goal;
      } else {
        target += copysignf(step, remaining);
      }
      last_tick = now;
    }

    // PD controller. Positive error = encoder angle must increase.
    const float err = target - trk.unwrapped();
    const float torque = kKp * err - kKd * trk.vel;

    // Positive Uq moves the shaft in direction `dir` found during calibration
    const float uq =
        clampf(static_cast<float>(cal.dir) * torque, -kMaxDriveV, kMaxDriveV);
    const float elec = wrap2Pi(
        static_cast<float>(cal.dir * kPolePairs) * trk.mech() - cal.zero_el);
    motor.setPhaseVoltage(uq, 0.0f, elec);
  }
}

// --------------------------------------------------------------- Console --
void printHelp(int test) {
  printf("\n=== Gimbal Test %d ===\n", test);
  if (test == 2) {
    printf("Prints both encoders 5x per second. Turn the shafts by hand.\n");
  } else if (test == 3) {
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

  if (test == 3) {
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

  if (test == 4) {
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
  if (test == 2) {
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
  } else if (test == 3) {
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
    if (fast_log && test == 4 && now >= next_log) {
      next_log = now + pdMS_TO_TICKS(20); // 50 Hz
      char b1[16], b2[16];
      const gimbal::AxisStatus &st = gimbal::status[axis];
      printf("LOG,%lu,%c,%s,%s\n", static_cast<unsigned long>(now),
             axis == 0 ? 'X' : 'Y',
             fmt(b1, sizeof b1, gimbal::target_rad[axis].load() * kRadToDeg),
             fmt(b2, sizeof b2, st.angle_rad.load() * kRadToDeg));
    } else if (!fast_log && now >= next_status) {
      next_status =
          now + pdMS_TO_TICKS(1000); // 1hz - change to adjust display speed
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

TaskHandle_t createSweepTestTask(SweepTestTaskConfig *config) {
  TaskHandle_t handle = nullptr;
  // Same priority as the Test 2/3 tasks, so it runs as soon as a frame arrives.
  // 1024 words: the task now calls printf (same as the console task)
  xTaskCreate(sweepTestTask, config->name, 1024, config,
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
