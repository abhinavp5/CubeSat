#include "GimbalAxis.h"
#include <math.h>

namespace {
constexpr float kPi = 3.14159265f;
constexpr float kTwoPi = 6.28318531f;
constexpr int kPP = 7; // 2804 motor: 7 pole pairs
constexpr float kPole = kTwoPi / kPP; // one electrical turn = 51.4 deg mech

// ---- Tuning: placeholders until tested on the bench ----
constexpr float kAlignVolts = 1.5f; // calibration strength
constexpr float kMoveVolts = 1.2f;  // field strength while moving
constexpr float kHoldVolts = 0.8f;  // field strength once arrived
constexpr float kMaxRate = 2.0f;    // max speed, mechanical rad/s (~115 deg/s)

// Monitor / Correct
constexpr float kSlipRad = 0.10f;   // flag a slip beyond ~6 deg
constexpr float kMaxLoad = 1.2f;    // max field lead over rotor, elec rad
constexpr float kDeadband = 0.005f; // ignore misses under ~0.3 deg
constexpr float kTrimGain = 0.002f; // trim speed (fraction of miss per update)
constexpr float kMaxTrim = 0.05f;   // max trim, ~3 deg
constexpr float kNewTarget = 0.0175f; // target change that resets trim (1 deg)

float wrapPi(float a) { return a - kTwoPi * floorf((a + kPi) / kTwoPi); }

float clampf(float v, float lo, float hi) {
  return v < lo ? lo : (v > hi ? hi : v);
}
} // namespace

GimbalAxis::GimbalAxis(ServoMotor &motor, Encoder &encoder)
    : motor_{motor}, encoder_{encoder} {}

bool GimbalAxis::init() {
  ready_ = motor_.init() && encoder_.init();
  if (!ready_) {
    start_error_ = "init failed (check pins)";
  }
  return ready_;
}

bool GimbalAxis::start() {
  calibrated_ = false;
  // Retry init if it failed at power-up (e.g. the magnet wasn't in place),
  // so fixing the hardware doesn't need a reset
  if (!ready_ && !init()) {
    return false;
  }
  if (!encoder_.start()) {
    start_error_ = "encoder did not start";
    return false;
  }
  motor_.enable();
  if (!calibrate()) {
    motor_.disable();
    return false;
  }
  start_error_ = "";
  return true;
}

void GimbalAxis::stop() {
  calibrated_ = false;
  motor_.disable();
}

void GimbalAxis::setTarget(float angle_rad) {
  const float t = clampf(angle_rad, -limit_, limit_);
  if (fabsf(t - target_) > kNewTarget) {
    trim_ = 0.0f; // a real new target: forget the old trim
  }
  target_ = t;
}

float GimbalAxis::angle() const { return wrapPi(last_enc_ - zero_); }

// Two reads: the first may be a frame that waited during a delay
bool GimbalAxis::freshAngle(float &out_rad) {
  EncoderSample s;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (encoder_.read(s, pdMS_TO_TICKS(50)) &&
        encoder_.read(s, pdMS_TO_TICKS(50)) && s.magnet_ok) {
      out_rad = s.radians();
      return true;
    }
    encoder_.restart();
  }
  return false;
}

// Learn two things once at startup:
//   m0_        which encoder angle the rotor sits at when the field angle is 0
//   direction_ whether the encoder angle rises or falls as the field turns
bool GimbalAxis::calibrate() {
  float a0 = 0.0f, a1 = 0.0f, a2 = 0.0f;

  // 1) Ramp up a field at angle 0 so the rotor snaps there gently
  for (int i = 1; i <= 50; ++i) {
    motor_.setPhaseVoltage(0.0f, kAlignVolts * i / 50.0f, 0.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(700));
  if (!freshAngle(a0)) {
    start_error_ = "no encoder reading (wiring or magnet)";
    return false;
  }

  // 2) Turn the field half an electrical turn (~26 deg mechanical)
  for (int i = 1; i <= 100; ++i) {
    motor_.setPhaseVoltage(0.0f, kAlignVolts, kPi * i / 100.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(300));
  if (!freshAngle(a1)) {
    start_error_ = "no encoder reading (wiring or magnet)";
    return false;
  }

  const float moved = wrapPi(a1 - a0);
  const float expected = kPi / kPP; // half an electrical turn, mechanical
  if (fabsf(moved) < 0.5f * expected) {
    start_error_ = "rotor did not move (motor power/wiring?)";
    return false;
  }
  if (fabsf(moved) > 1.5f * expected) {
    start_error_ = "rotor moved too far (pole pairs or wiring?)";
    return false;
  }
  direction_ = (moved > 0.0f) ? 1 : -1;

  // 3) Turn back to field angle 0 and record exactly where the rotor sits
  for (int i = 99; i >= 0; --i) {
    motor_.setPhaseVoltage(0.0f, kAlignVolts, kPi * i / 100.0f);
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  vTaskDelay(pdMS_TO_TICKS(500));
  if (!freshAngle(a2)) {
    start_error_ = "no encoder reading (wiring or magnet)";
    return false;
  }

  m0_ = a2;
  last_enc_ = a2;
  f_cmd_ = 0.0f;
  trim_ = 0.0f;
  err_ = 0.0f;
  slipped_ = false;
  slip_count_ = 0;
  have_tick_ = false;
  motor_.setPhaseVoltage(0.0f, kHoldVolts, f_cmd_);
  calibrated_ = true;
  return true;
}

void GimbalAxis::update(const EncoderSample &s) {
  if (!calibrated_) {
    return;
  }
  last_enc_ = s.radians();
  magnet_ok_ = s.magnet_ok;

  // Time since the last update
  if (!have_tick_) {
    have_tick_ = true;
    last_tick_ = s.tick;
    return;
  }
  const TickType_t dticks = s.tick - last_tick_;
  if (dticks == 0) {
    return; // same millisecond as last time
  }
  last_tick_ = s.tick;
  const float dt =
      clampf(static_cast<float>(dticks) / configTICK_RATE_HZ, 0.0f, 0.02f);

  const bool use_encoder = (mode_ != Mode::OpenLoop);
  if (use_encoder && !s.magnet_ok) {
    motor_.setPhaseVoltage(0.0f, 0.0f, f_cmd_); // bad reading: go limp, don't act on it
    return;
  }

  // ---- 1) Stepper motion: slide the field toward the target ----
  const float theta = wrapPi(zero_ + target_); // target, encoder frame
  float est = m0_ + direction_ * f_cmd_ / kPP; // where the rotor should be
  // The trim only applies in Correct mode, so switching modes in Test 4
  // compares them fairly (a trim learned in Correct mode is not reused)
  const float trim = (mode_ == Mode::Correct) ? trim_ : 0.0f;
  const float goal = wrapPi(theta + trim - est); // still to travel (mech)
  const float step = kMaxRate * dt;
  f_cmd_ += direction_ * kPP * clampf(goal, -step, step);
  const bool moving = fabsf(goal) > step;

  // Keep f_cmd_ small: one whole mechanical turn changes nothing physically
  const float full_turn = kPP * kTwoPi;
  if (f_cmd_ > 4.0f * full_turn) {
    f_cmd_ -= full_turn;
  } else if (f_cmd_ < -4.0f * full_turn) {
    f_cmd_ += full_turn;
  }

  // ---- 2) Monitor: compare the encoder with where the rotor should be ----
  if (!use_encoder) {
    err_ = 0.0f; // OpenLoop does not check, so it has nothing to report
    slipped_ = false;
  } else {
    est = m0_ + direction_ * f_cmd_ / kPP;
    err_ = wrapPi(last_enc_ - est);
    // Count each new slip once: the moment the error first goes over the
    // limit (Monitor and Correct both count, so their numbers compare)
    const bool was_slipped = slipped_;
    slipped_ = fabsf(err_) > kSlipRad;
    if (slipped_ && !was_slipped) {
      ++slip_count_;
    }

    // ---- 3) Correct ----
    if (mode_ == Mode::Correct) {
      // a) Rotor skipped whole steps: fix the bookkeeping. Shifting the field
      //    by whole electrical turns doesn't move it physically.
      const int k = static_cast<int>(lroundf(err_ / kPole));
      if (k != 0) {
        f_cmd_ += direction_ * kTwoPi * k;
        err_ -= k * kPole;
      }
      // b) Don't let the field get further ahead than the rotor can follow
      const float load = -direction_ * kPP * err_; // field lead, elec rad
      if (load > kMaxLoad) {
        f_cmd_ -= load - kMaxLoad;
      } else if (load < -kMaxLoad) {
        f_cmd_ -= load + kMaxLoad;
      }
      // c) Arrived but a little off: slowly trim the stopping point
      if (!moving) {
        const float miss = wrapPi(theta - last_enc_);
        if (fabsf(miss) > kDeadband) {
          trim_ = clampf(trim_ + kTrimGain * miss, -kMaxTrim, kMaxTrim);
        }
      }
    }
  }

  motor_.setPhaseVoltage(0.0f, moving ? kMoveVolts : kHoldVolts, f_cmd_);
}
