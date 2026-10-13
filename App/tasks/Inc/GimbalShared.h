#ifndef GIMBAL_SHARED_H
#define GIMBAL_SHARED_H

// Values shared between tasks. Each is a std::atomic, so one task can write
// while another reads without locks.
//
//   target_rad  written by MotorControllerTask (flight) or the serial console
//               (Test 3); read by the gimbal axis tasks
//   status      written by the axis/encoder tasks; read by the console to
//               print

#include <atomic>
#include <stdint.h>

namespace gimbal {

constexpr int kAxisX = 0; // roll
constexpr int kAxisY = 1; // pitch
constexpr int kAxisCount = 2;

// Target angle per axis, mechanical radians relative to that axis's zero
inline std::atomic<float> target_rad[kAxisCount];

// Requests from the console, applied by the axis task (0xFF = none)
inline std::atomic<uint8_t> mode_request[kAxisCount]{{0xFF}, {0xFF}};
inline std::atomic<bool> zero_request[kAxisCount];

struct AxisStatus {
  std::atomic<float> angle_rad;    // encoder angle (relative to zero)
  std::atomic<float> error_rad;    // encoder minus where it should be
  std::atomic<uint16_t> raw;       // raw encoder count 0..4095
  std::atomic<uint8_t> enc_status; // AS5600 STATUS register
  std::atomic<bool> magnet_ok;
  std::atomic<bool> calibrated;
  std::atomic<bool> slipped;
  std::atomic<uint32_t> slips;
  std::atomic<uint8_t> mode;
  std::atomic<uint32_t> samples; // encoder frames received
  std::atomic<uint32_t> i2c_errors;
};
inline AxisStatus status[kAxisCount];

} // namespace gimbal

#endif /* GIMBAL_SHARED_H */
