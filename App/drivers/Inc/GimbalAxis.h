#ifndef GIMBAL_AXIS_H
#define GIMBAL_AXIS_H

#include "Encoder.h" // reads shaft angle (Test 1)
#include "ServoMotor.h" // points the magnetic field (Test 2)
#include <stdint.h>

// One gimbal axis: a ServoMotor plus the Encoder on the same shaft.
//
// How it moves (no PID):
//   The motor is driven like a stepper. To reach a target angle, the code
//   slides the motor's magnetic field toward that angle at a fixed speed and
//   the rotor follows it. The encoder is then used, depending on the mode,
//   to check and correct that the rotor really followed.
//
//   Mode::OpenLoop  stepper-style only; the encoder is ignored after startup
//   Mode::Monitor   same motion, plus compares the encoder with where the
//                   rotor should be and flags slips (error(), slipped())
//   Mode::Correct   Monitor, plus: holds the field back if the rotor lags,
//                   fixes whole-step slips, and slowly trims away a small
//                   steady miss once it has stopped
//
// Angles are MECHANICAL radians relative to the zero set with setZero().
//
// Threading: init() from app_main before tasks start. Everything else from
// the one task that owns this axis (start() makes the encoder notify the
// calling task).
class GimbalAxis {
public:
  enum class Mode : uint8_t { OpenLoop, Monitor, Correct };

  GimbalAxis(ServoMotor &motor, Encoder &encoder);

  bool init();  // motor + encoder hardware; call once from app_main
  bool start(); // from the axis task: enables the motor, starts the encoder,
                // calibrates (~4 s, rotor moves about +/-26 degrees)
  void stop();  // motor off (limp)

  void setMode(Mode mode) { mode_ = mode; }
  void setZero(float encoder_rad) { zero_ = encoder_rad; } // encoder angle = 0
  void setLimit(float rad) { limit_ = rad; } // max |target| allowed
  void setTarget(float angle_rad);           // clamped to +/- limit
  void update(const EncoderSample &sample);  // call for every new sample

  // Read-outs (for printing / telemetry)
  Mode mode() const { return mode_; }
  bool calibrated() const { return calibrated_; }
  float target() const { return target_; }
  float angle() const;                 // encoder reading relative to zero
  float error() const { return err_; } // encoder minus where it should be
  bool slipped() const { return slipped_; }
  uint32_t slipCount() const { return slip_count_; } // slips since startup
  bool magnetOk() const { return magnet_ok_; }
  const char *startError() const { return start_error_; }

private:
  bool calibrate();
  bool freshAngle(float &out_rad); // gets encoder reading during calibration

  ServoMotor &motor_;
  Encoder &encoder_;
  Mode mode_ = Mode::Monitor;
  bool ready_ = false;
  bool calibrated_ = false;
  const char *start_error_ = "not started";

  // set by calibrate()
  int direction_ = 1; // +1 if the encoder angle rises as the field angle rises
  float m0_ = 0.0f;   // encoder angle (rad) when the field angle is 0

  float zero_ = 0.0f;
  float limit_ = 3.14159265f;
  float target_ = 0.0f;
  float f_cmd_ = 0.0f; // field angle being commanded (electrical, unwrapped)
  float trim_ = 0.0f;  // Correct mode: small offset learned while settled

  // last update
  bool have_tick_ = false;
  TickType_t last_tick_ = 0;
  float last_enc_ = 0.0f;
  float err_ = 0.0f;
  bool slipped_ = false;
  bool magnet_ok_ = false;
  uint32_t slip_count_ = 0;
};

#endif /* GIMBAL_AXIS_H */
