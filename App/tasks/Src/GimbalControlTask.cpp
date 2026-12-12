#include "GimbalControlTask.h"

#include "DebugUart.h"
#include "TaskCommon.h"
#include "WriteToFlashTask.h"
#include "gimbal_hw.h"
#include <atomic>
#include <initializer_list>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// 1-axis gimbal control loop. See GimbalControlTask.h and GIMBAL_TESTS.md
// ("1-axis gimbal") for how it works and how to fill it in.
// if needed, can start this loop by setting motor X and Y's angle through
// serial terminal
namespace gimbal_ctl {

// =============================================================================
//  FILL THESE IN
// =============================================================================

// Step 1: leave this true for the first run after the motors are mounted.
// Setup mode never powers both motors at once. It measures each motor's
// `dir` and `elec_offset` (one motor at a time, the other unpowered, about
// 26 deg of shaft motion each), then prints both encoder angles while you
// move the gimbal by hand. Copy the printed numbers into kX / kY below, then
// set this to false to run the control loop.
constexpr bool kSetupMode = false;

constexpr float kNotSet =
    -1000.0f; // the loop refuses to run while any is unset

struct MotorSettings {
  const char *name;
  float home_deg; // encoder angle (0..360) with the gimbal at home/level
  int sign;       // +1/-1: makes +offset turn the gimbal the same way on both
  int dir;        // +1/-1, printed by setup mode
  float elec_offset; // electrical rad, printed by setup mode
};

// +offset must turn the gimbal the way +pitch tilts the sensor, so that -pitch
// cancels it. If the gimbal follows the tilt instead, flip BOTH signs.
//                         name  home_deg  sign  dir  elec_offset
constexpr MotorSettings kX{"X", 187.5f, -1, -1, 1.5166f};
constexpr MotorSettings kY{"Y", 262.2f, +1, -1, 0.0363f};

// Limits and tuning (Test 5's gains as a start; tune on the bench)
constexpr float kMaxOffsetDeg = 75.0f;  // never command beyond home +/- this
                                        // (hand-swept travel: -80 to +92)
constexpr float kRateDegS = 70.0f;     // setpoint speed
constexpr float kMaxDisagreeDeg = 5.0f; // X and Y encoders must agree within
constexpr float kKp = 4.0f;             // volts per rad of error
constexpr float kKd = 0.06f;            // volts per rad/s (damping)
constexpr float kMaxDriveV = 2.0f;      // per motor

// Settled trim (Test 4's Correct mode): once the setpoint has arrived, a miss
// bigger than kTrimDeadbandDeg slowly shifts where each motor aims until it
// stops on target. Fixes stopping a few degrees short (cogging, friction).
// Capped at kMaxTrimDeg; any new command (> 1 deg change) resets it.
constexpr bool kUseTrim = true;
constexpr float kTrimDeadbandDeg = 0.3f; // misses smaller than this are fine
constexpr float kTrimRate = 2.0f;    // fraction of the miss added per second
constexpr float kMaxTrimDeg = 5.0f;  // max aim shift
constexpr bool kAutoStart = true;    // false: wait for `g` on the console
constexpr bool kUseAdcsInput = true; // offsetFromInput() sets the offset. No
                                     // effect when the config has no Adcs

// true:  real gimbal. Both motors on one shaft: one loop on encoder X drives
//        both, and encoder Y must agree within kMaxDisagreeDeg.
// false: bench. Motors NOT connected: each motor follows the same offset on
//        its own encoder, and there is no X/Y agreement check.
constexpr bool kSharedShaft = true;

// =============================================================================
//  INPUT FROM THE ADCS (fill in readInput and offsetFromInput)
// =============================================================================

// struct containing ADCS data that is the input to the gimbal
struct GimbalInput {
  bool valid = false; // false if there is no ADCS data; true when it holds a
                      // real reading
  uint32_t timestamp_ms = 0; // ADCS time of the sample --> used by the control
                             // loop to spot a new sample
  float roll_deg = 0.0f;     // rotation abt the board's x axis
  float pitch_deg = 0.0f;    // rotation abt the y-axis
  float yaw_deg = 0.0f;      // rotation abt the z-axis
};

// converts ADCS quaternion attitute data (describing 3D rotation) output to
// degrees
void quatToEuler(const float q[4], GimbalInput &in) {
  // q = {w, x, y, z}, per the ADCS team's message (rx_adcs_packet in adcs.h)
  const float w = q[0], x = q[1], y = q[2], z = q[3];
  const float kDeg = 57.2957795f;
  float sp = 2.0f * (w * y - z * x);
  sp = sp > 1.0f ? 1.0f : (sp < -1.0f ? -1.0f : sp);
  in.roll_deg =
      atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * kDeg;
  in.pitch_deg = asinf(sp) * kDeg;
  in.yaw_deg =
      atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * kDeg;
}

// FILL: get the latest attitude. Returns false when there is none. The Adcs
// object is only updated if app_main also starts createAdcsTask().
bool readInput(Adcs *adcs, GimbalInput &in) {
  if (adcs == nullptr) {
    return false;
  }
  ADCSsample s;
  if (!adcs->latest(s)) {
    return false;
  }
  quatToEuler(s.quaternion, in);
  in.timestamp_ms = s.timestamp;
  in.valid = true;
  return true;
}

// FILL: your rules. Called once per NEW ADCS sample (not every loop).
// offset_deg comes in as the current command; set it and return true to
// move, return false to leave the gimbal where it is. Both motors always move
// together; the result is clamped to +/-kMaxOffsetDeg.
bool offsetFromInput(const GimbalInput &in, float &offset_deg) {
  // The ADCS is fixed to the satellite body, so cancel the body's tilt:
  // body tilts +10 deg, gimbal goes -10 deg. Beyond +/-kMaxOffsetDeg the
  // gimbal stops at the limit.
  const float wanted = -in.pitch_deg;

  // Ignore changes smaller than this so sensor noise doesn't make it jitter
  constexpr float kChangeDeadbandDeg = 0.5f;
  if (fabsf(wanted - offset_deg) < kChangeDeadbandDeg) {
    return false;
  }
  offset_deg = wanted;
  return true;
}

// =============================================================================
//  Below here: no fill-ins needed
// =============================================================================

constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.28318531f;
constexpr float kDegToRad = 0.0174532925f;
constexpr float kRadToDeg = 57.2957795f;
constexpr float kRadPerCount = kTwoPi / 4096.0f; // AS5600
constexpr int kPolePairs = 7;                    // 2804
constexpr float kSetupVolts = 2.0f;              // setup field (same as Test 5)
constexpr TickType_t kStaleTicks = pdMS_TO_TICKS(50);
constexpr TickType_t kVelWindowTicks = pdMS_TO_TICKS(5);
// Control loop period: 2 ms = 500 Hz. The CPU runs at 16 MHz (HSI, no PLL),
// and 1 kHz plus two encoder streams left the console no CPU time.
constexpr TickType_t kLoopTicks = 2;

// Loops instead of fmodf: fmodf is slow at 16 MHz, and inputs here are only a
// few turns out of range
float wrap2Pi(float x) {
  while (x >= kTwoPi) {
    x -= kTwoPi;
  }
  while (x < 0.0f) {
    x += kTwoPi;
  }
  return x;
}
float wrapPi(float x) { return wrap2Pi(x + kPi) - kPi; }
float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}

// printf here has no %f
const char *fmt(char *buf, size_t n, float v, int decimals = 1) {
  long scale = 1;
  for (int i = 0; i < decimals; ++i) {
    scale *= 10;
  }
  long x = lroundf(v * static_cast<float>(scale));
  const char *sign = x < 0 ? "-" : "";
  x = labs(x);
  if (decimals == 0) {
    snprintf(buf, n, "%s%ld", sign, x);
  } else {
    snprintf(buf, n, "%s%ld.%0*ld", sign, x / scale, decimals, x % scale);
  }
  return buf;
}

// ---- Encoder readers ----
// Each encoder notifies the task that started it, so each gets its own task;
// the control loop reads the latest values from here.
struct EncoderFeed {
  Encoder *enc = nullptr;
  const char *name = "";
  std::atomic<uint16_t> raw{0};
  std::atomic<uint32_t> tick{0};
  std::atomic<uint32_t> frames{0};
  std::atomic<bool> magnet_ok{false};
};
EncoderFeed feed[2]; // 0 = X, 1 = Y

bool isFresh(int i, TickType_t now) {
  return feed[i].frames.load() > 0 && feed[i].magnet_ok.load() &&
         (now - feed[i].tick.load()) < kStaleTicks;
}
float angleRad(int i) { return feed[i].raw.load() * kRadPerCount; }

void encoderReaderTask(void *arg) {
  EncoderFeed &f = *static_cast<EncoderFeed *>(arg);
  while (!f.enc->start()) {
    printf("[Enc %s] stream did not start, retrying\n", f.name);
    vTaskDelay(pdMS_TO_TICKS(1000));
  }
  EncoderSample s;
  for (;;) {
    if (!f.enc->read(s, pdMS_TO_TICKS(20))) {
      f.enc->restart(); // the control loop sees the gap through `tick`
      continue;
    }
    f.raw.store(s.angle);
    f.magnet_ok.store(s.magnet_ok);
    f.tick.store(s.tick);
    f.frames.fetch_add(1);
    // Wake at most once per ms. The stream keeps running meanwhile; waking on
    // every frame (~1300/s per encoder) left the 16 MHz CPU no time for the
    // console.
    vTaskDelay(1);
  }
}

// ---- Shared with the console ----
enum State : uint8_t { kOff, kRunning, kPaused, kFault };
std::atomic<float> cmd_offset_deg{0.0f};
std::atomic<bool> go_request{false};
std::atomic<bool> stop_request{false};
std::atomic<uint8_t> st_state{kOff};
std::atomic<const char *> st_reason{""};
std::atomic<float> st_target_deg{0.0f};
std::atomic<float> st_pos_deg[2]{{0.0f}, {0.0f}};

// ---- Setup mode ----
// Waits for two new frames so the angle is current
bool freshAngle(int i, float &rad) {
  const uint32_t start = feed[i].frames.load();
  for (int t = 0; t < 200; ++t) {
    vTaskDelay(1);
    if (feed[i].frames.load() - start >= 2 && feed[i].magnet_ok.load()) {
      rad = angleRad(i);
      return true;
    }
  }
  return false;
}

// Returns nullptr or the failure reason.
const char *measureMotor(int i, ServoMotor &m, int &dir, float &offset) {
  m.enable();
  for (int k = 1; k <= 50; ++k) { // ramp a field at electrical angle 0
    m.setPhaseVoltage(0.0f, kSetupVolts * k / 50.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(700));
  float a0, a1, a2;
  if (!freshAngle(i, a0)) {
    return "no encoder reading";
  }
  for (int k = 1; k <= 100; ++k) { // half an electrical turn (~26 deg)
    m.setPhaseVoltage(0.0f, kSetupVolts, kPi * k / 100.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(300));
  if (!freshAngle(i, a1)) {
    return "no encoder reading";
  }
  const float moved = wrapPi(a1 - a0);
  const float expected = kPi / kPolePairs;
  if (fabsf(moved) < 0.5f * expected) {
    return "shaft did not move (power, wiring, or the mechanism is stuck)";
  }
  if (fabsf(moved) > 1.5f * expected) {
    return "shaft moved too far (pole pairs or encoder)";
  }
  dir = moved > 0.0f ? 1 : -1;
  for (int k = 99; k >= 0; --k) { // back to electrical angle 0
    m.setPhaseVoltage(0.0f, kSetupVolts, kPi * k / 100.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(500));
  if (!freshAngle(i, a2)) {
    return "no encoder reading";
  }
  offset = wrap2Pi(static_cast<float>(dir * kPolePairs) * a2);
  return nullptr;
}

[[noreturn]] void runSetup(const GimbalControlConfig &c) {
  ServoMotor *motor[2] = {c.motor_x, c.motor_y};
  char b1[16], b2[16], b3[16], b4[16];
  motor[0]->disable();
  motor[1]->disable();
  printf("\n=== Gimbal SETUP: one motor at a time ===\n");
  vTaskDelay(pdMS_TO_TICKS(500)); // let both encoder streams start

  for (int i = 0; i < 2; ++i) {
    motor[1 - i]->disable(); // the other motor stays unpowered
    printf("[Setup %s] measuring (shaft moves ~26 deg)\n", feed[i].name);
    int dir = 0;
    float off = 0.0f;
    const char *err = measureMotor(i, *motor[i], dir, off);
    motor[i]->disable();
    if (err) {
      printf("[Setup %s] FAILED: %s\n", feed[i].name, err);
    } else {
      printf("[Setup %s] dir = %d, elec_offset = %s\n", feed[i].name, dir,
             fmt(b1, sizeof b1, off, 4));
    }
    vTaskDelay(pdMS_TO_TICKS(1000));
  }

  // puts, not printf: printf here cuts anything past 191 characters
  puts("\nCopy dir and elec_offset into kX / kY. Both motors are now off.\n"
       "Move the gimbal by hand to home: those angles are home_deg.\n"
       "Then type r and tilt it the way you want +offset to go: the hint\n"
       "gives kY.sign (with kX.sign = +1). Both moves should be equal.\n");
  float base[2] = {0.0f, 0.0f};
  bool have_base = false;
  for (;;) {
    char ch;
    if (debug_uart_getc(ch, pdMS_TO_TICKS(500)) && (ch == 'r' || ch == 'R')) {
      have_base = false;
    }
    const TickType_t now = xTaskGetTickCount();
    if (!isFresh(0, now) || !isFresh(1, now)) {
      printf("encoder X %s, Y %s\n", isFresh(0, now) ? "ok" : "NO DATA",
             isFresh(1, now) ? "ok" : "NO DATA");
      continue;
    }
    const float th[2] = {angleRad(0), angleRad(1)};
    if (!have_base) {
      base[0] = th[0];
      base[1] = th[1];
      have_base = true;
    }
    const float dx = wrapPi(th[0] - base[0]) * kRadToDeg;
    const float dy = wrapPi(th[1] - base[1]) * kRadToDeg;
    printf("X %s deg  Y %s deg   moved since r: X %s  Y %s",
           fmt(b1, sizeof b1, th[0] * kRadToDeg),
           fmt(b2, sizeof b2, th[1] * kRadToDeg), fmt(b3, sizeof b3, dx),
           fmt(b4, sizeof b4, dy));
    if (fabsf(dx) > 5.0f) {
      printf("  -> kY.sign = %s", dx * dy > 0.0f ? "+1" : "-1");
      if (fabsf(fabsf(dx) - fabsf(dy)) > 0.2f * fabsf(dx)) {
        printf("  (X and Y disagree on the distance!)");
      }
    }
    printf("\n");
  }
}

bool settingsFilled() {
  bool ok = true;
  for (const MotorSettings *m : {&kX, &kY}) {
    if (m->home_deg == kNotSet || m->elec_offset == kNotSet ||
        (m->dir != 1 && m->dir != -1) || (m->sign != 1 && m->sign != -1)) {
      printf(
          "[Gimbal] k%s is not filled in (home_deg, sign, dir, elec_offset)\n",
          m->name);
      ok = false;
    }
  }
  return ok;
}

// ---- Control loop ----
void controlTask(void *arg) {
  const GimbalControlConfig &c = *static_cast<GimbalControlConfig *>(arg);
  ServoMotor *motor[2] = {c.motor_x, c.motor_y};
  const MotorSettings *set[2] = {&kX, &kY};

  if (kSetupMode) {
    runSetup(c);
  }
  motor[0]->disable();
  motor[1]->disable();
  if (!settingsFilled()) {
    st_state.store(kFault);
    st_reason.store("settings not filled in (GimbalControlTask.cpp)");
    vTaskSuspend(nullptr);
  }

  bool armed = kAutoStart;
  bool active = false; // motors powered
  // Per motor. With kSharedShaft both use encoder X, so both entries match.
  float target[2] = {0.0f, 0.0f}; // rad, ramped toward the command
  float vel[2] = {0.0f, 0.0f}, vel_pos[2] = {0.0f, 0.0f};
  float trim[2] = {0.0f, 0.0f}; // rad, settled trim per motor
  float trim_goal = 0.0f;       // the command the trim was learned for
  TickType_t vel_tick = 0;
  uint32_t last_input_ts = 0;
  TickType_t last_wake = xTaskGetTickCount();
  st_state.store(armed ? kPaused : kOff);
  st_reason.store(armed ? "starting" : "type g to start");

  auto powerOff = [&](State s, const char *why) {
    motor[0]->disable();
    motor[1]->disable();
    active = false;
    st_state.store(s);
    st_reason.store(why);
  };

  for (;;) {
    vTaskDelayUntil(&last_wake, kLoopTicks);
    const TickType_t now = xTaskGetTickCount();

    // Where each encoder says the gimbal is, as an offset from home
    float th[2], pos[2];
    for (int i = 0; i < 2; ++i) {
      th[i] = angleRad(i);
      pos[i] = set[i]->sign * wrapPi(th[i] - set[i]->home_deg * kDegToRad);
      st_pos_deg[i].store(pos[i] * kRadToDeg);
    }

    if (stop_request.exchange(false)) {
      armed = false;
      powerOff(kOff, "stopped (type g to start)");
    }
    if (go_request.exchange(false)) {
      armed = true;
    }
    if (!armed) {
      continue;
    }
    if (!isFresh(0, now) || !isFresh(1, now)) {
      powerOff(kPaused, "waiting for both encoders"); // resumes by itself
      continue;
    }
    if (kSharedShaft &&
        fabsf(wrapPi(pos[0] - pos[1])) > kMaxDisagreeDeg * kDegToRad) {
      armed = false; // latched: needs `g`
      powerOff(kFault, "X and Y encoders disagree (check home_deg / sign)");
      continue;
    }

    // Shared shaft: encoder X is the reference for both (Y is the check).
    // Bench: each motor uses its own encoder.
    const float p[2] = {pos[0], kSharedShaft ? pos[0] : pos[1]};
    if (!active) {
      // Start from where each motor is, so powering on never jumps
      motor[0]->enable();
      motor[1]->enable();
      active = true;
      for (int i = 0; i < 2; ++i) {
        target[i] = p[i];
        vel[i] = 0.0f;
        vel_pos[i] = p[i];
        trim[i] = 0.0f;
      }
      vel_tick = now;
      st_state.store(kRunning);
      st_reason.store("");
    }

    if (kUseAdcsInput) {
      GimbalInput in;
      if (readInput(c.adcs, in) && in.valid &&
          in.timestamp_ms != last_input_ts) {
        last_input_ts = in.timestamp_ms;
        float off = cmd_offset_deg.load();
        if (offsetFromInput(in, off)) {
          cmd_offset_deg.store(clampf(off, -kMaxOffsetDeg, kMaxOffsetDeg));
        }
      }
    }

    // Ramp the setpoint toward the command
    const float goal =
        clampf(cmd_offset_deg.load(), -kMaxOffsetDeg, kMaxOffsetDeg) *
        kDegToRad;
    const float step = kRateDegS * kDegToRad * kLoopTicks / configTICK_RATE_HZ;
    for (int i = 0; i < 2; ++i) {
      target[i] += clampf(goal - target[i], -step, step);
    }
    st_target_deg.store(target[0] * kRadToDeg);

    // Velocity over >= 5 ms windows, lightly filtered
    if (now - vel_tick >= kVelWindowTicks) {
      for (int i = 0; i < 2; ++i) {
        const float v =
            (p[i] - vel_pos[i]) * configTICK_RATE_HZ / (now - vel_tick);
        vel[i] += 0.5f * (v - vel[i]);
        vel_pos[i] = p[i];
      }
      vel_tick = now;
    }

    // Settled trim: a new command forgets the old trim; once a motor's
    // setpoint has arrived, nudge its aim by a fraction of the miss
    if (fabsf(goal - trim_goal) > kDegToRad) {
      trim_goal = goal;
      trim[0] = trim[1] = 0.0f;
    }
    if (kUseTrim) {
      const float dt = static_cast<float>(kLoopTicks) / configTICK_RATE_HZ;
      for (int i = 0; i < 2; ++i) {
        const float miss = goal - p[i];
        const bool arrived = fabsf(target[i] - goal) < 1e-4f; // ramp finished
        if (arrived && fabsf(miss) > kTrimDeadbandDeg * kDegToRad) {
          trim[i] = clampf(trim[i] + kTrimRate * miss * dt,
                           -kMaxTrimDeg * kDegToRad, kMaxTrimDeg * kDegToRad);
        }
      }
    }

    // PD law per motor. Shared shaft: both get the same torque from encoder X.
    for (int i = 0; i < 2; ++i) {
      const float torque = kKp * (target[i] + trim[i] - p[i]) - kKd * vel[i];
      const MotorSettings &m = *set[i];
      const float uq = clampf(static_cast<float>(m.dir * m.sign) * torque,
                              -kMaxDriveV, kMaxDriveV);
      const float elec = wrap2Pi(
          static_cast<float>(m.dir * kPolePairs) * th[i] - m.elec_offset);
      motor[i]->setPhaseVoltage(uq, 0.0f, elec);
    }
  }
}

// ---- Console: commands in, status out (printing never delays control) ----
void printHelp() {
  // Two calls: printf here cuts anything past 191 characters
  printf("\n=== Gimbal (1-axis, both motors together) ===\n"
         "t <deg>  move to home + deg (both motors), limit +/-%d\n",
         static_cast<int>(kMaxOffsetDeg));
  puts("s        stop: both motors off\n"
       "g        go: hold where it is, then move to the command\n"
       "q        pause/resume status printing\n"
       "l        list files on flash\n"
       "d <name> send a file as hex (tools/console.html)\n"
       "h        this help\n");
}

void consoleTask(void *arg) {
  static const char *const kStateName[] = {"OFF", "RUN", "PAUSED", "FAULT"};
  char line[32];
  size_t len = 0;
  // Following the ADCS: housekeeping already prints the state, `q` turns this
  // on
  bool quiet = static_cast<GimbalControlConfig *>(arg)->adcs != nullptr;
  TickType_t next_print = 0;
  char b1[16], b2[16], b3[16], b4[16];
  printHelp();
  for (;;) {
    char ch;
    // While sending a file, one line per pass, so `s` still works at once.
    // No echo then: an echoed character lands at the start of the next hex
    // line and corrupts the download.
    const bool sending = flash_dump_step();
    if (debug_uart_getc(ch, sending ? 0 : pdMS_TO_TICKS(10))) {
      if (ch == '\r' || ch == '\n') {
        if (len > 0) {
          line[len] = '\0';
          len = 0;
          printf("\n");
          if (line[0] == 't') {
            const float d = clampf(strtof(line + 1, nullptr), -kMaxOffsetDeg,
                                   kMaxOffsetDeg);
            cmd_offset_deg.store(d);
            printf("command = home %s deg\n", fmt(b1, sizeof b1, d));
          } else if (line[0] == 's') {
            stop_request.store(true);
          } else if (line[0] == 'g') {
            go_request.store(true);
          } else if (line[0] == 'q') {
            quiet = !quiet;
          } else if (!flash_command(line)) {
            printHelp();
          }
        }
      } else if ((ch == '\b' || ch == 0x7F) && len > 0) {
        --len;
        if (!sending) {
          printf("\b \b");
          fflush(stdout);
        }
      } else if (len < sizeof line - 1 && ch >= ' ') {
        line[len++] = ch;
        if (!sending) {
          printf("%c", ch);
          fflush(stdout);
        }
      }
    }
    const TickType_t now = xTaskGetTickCount();
    if (!quiet && len == 0 && now >= next_print) {
      next_print = now + pdMS_TO_TICKS(500);
      const uint8_t s = st_state.load();
      const float px = st_pos_deg[0].load(), py = st_pos_deg[1].load();
      printf("%s  cmd %s  target %s  X %s  Y %s deg", kStateName[s < 4 ? s : 3],
             fmt(b1, sizeof b1, cmd_offset_deg.load()),
             fmt(b2, sizeof b2, st_target_deg.load()), fmt(b3, sizeof b3, px),
             fmt(b4, sizeof b4, py));
      // Raw encoder angles: what home_deg is compared against
      printf("  (raw X %s  Y %s)  %s\n",
             fmt(b1, sizeof b1, angleRad(0) * kRadToDeg),
             fmt(b2, sizeof b2, angleRad(1) * kRadToDeg), st_reason.load());
    }
  }
}

} // namespace gimbal_ctl

void createGimbalControlTasks(GimbalControlConfig *config) {
  using namespace gimbal_ctl;
  feed[0].enc = config->encoder_x;
  feed[0].name = "X";
  feed[1].enc = config->encoder_y;
  feed[1].name = "Y";
  // Readers and control above the console, so printing never delays control
  bool ok = xTaskCreate(encoderReaderTask, "Enc X", 512, &feed[0],
                        tasks::DEFAULT_PRIORITY + 2, nullptr) == pdPASS;
  ok &= xTaskCreate(encoderReaderTask, "Enc Y", 512, &feed[1],
                    tasks::DEFAULT_PRIORITY + 2, nullptr) == pdPASS;
  ok &= xTaskCreate(controlTask, "Gimbal Ctl", 1024, config,
                    tasks::DEFAULT_PRIORITY + 2, nullptr) == pdPASS;
  if (!kSetupMode) { // setup mode prints and reads the terminal itself
    ok &= xTaskCreate(consoleTask, "Gimbal Con", 1536, config,
                      tasks::DEFAULT_PRIORITY, nullptr) == pdPASS;
  }
  report("Gimbal tasks", ok);
}

GimbalStatus gimbal_status() {
  using namespace gimbal_ctl;
  return {st_state.load(), st_pos_deg[0].load(), st_pos_deg[1].load(),
          st_reason.load()};
}
