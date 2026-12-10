#ifndef GIMBAL_SHARED_H
#define GIMBAL_SHARED_H

// Encoder readings for test 2: each encoder task writes its entry, the console
// prints it. Each field is a std::atomic, so no locks. Flight does not use
// this; the 1-axis loop keeps its own state (GimbalControlTask.cpp).

#include <atomic>
#include <stdint.h>

namespace gimbal {

constexpr int kAxisX = 0;
constexpr int kAxisY = 1;
constexpr int kAxisCount = 2;

struct AxisStatus {
  std::atomic<float> angle_rad;    // encoder angle
  std::atomic<uint16_t> raw;       // raw encoder count 0..4095
  std::atomic<uint8_t> enc_status; // AS5600 STATUS register
  std::atomic<uint32_t> samples;   // encoder frames received
  std::atomic<uint32_t> i2c_errors;
};
inline AxisStatus status[kAxisCount];

} // namespace gimbal

#endif /* GIMBAL_SHARED_H */
