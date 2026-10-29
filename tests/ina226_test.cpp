// c++ -std=c++17 -I App/drivers/Inc tests/ina226_test.cpp
#define INA226_HOST_TEST
// Datasheet Table 6-1:
// 2 mΩ, 10 A load, 12 V bus → shunt 8000, bus 9584, current 10000, power 4792
// at a 1 mA current LSB. Eq. 2 for 15 A max on that shunt gives CAL 5592.
#include "ina226.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

static void expect(bool ok, const char *msg) {
  if (!ok) {
    fprintf(stderr, "fail: %s\n", msg);
    exit(1);
  }
}

static bool near(float got, float want, float tol) {
  return std::fabs(got - want) <= tol;
}

int main() {
  uint16_t cal = 0;
  float lsb = 0.f;
  expect(ina226_calibrate(0.002f, 15.f, cal, lsb), "15 A, 2 mΩ");
  expect(cal == 5592, "CAL");
  expect(lsb == static_cast<float>(0.00512 / (5592.0 * double(0.002f))), "lsb");

  expect(ina226_calibrate(0.001f, 1.f, cal, lsb), "clamp");
  expect(cal == 65535, "clamped CAL");

  expect(!ina226_calibrate(0.1f, 1.f, cal, lsb), "over 81.92 mV");
  expect(!ina226_calibrate(0.f, 1.f, cal, lsb), "zero shunt");
  expect(!ina226_calibrate(0.002f, -1.f, cal, lsb), "negative current");

  // Table 6-1, with the example's chosen 1 mA/bit (CAL 2560, power LSB 25 mW).
  Ina226Sample s = ina226_convert(8000, 9584, 10000, 4792, 0.001f);
  expect(near(s.shunt_v, 0.020f, 1e-5f), "shunt");
  expect(near(s.bus_v, 11.98f, 1e-3f), "bus");
  expect(near(s.current_a, 10.f, 1e-4f), "current");
  expect(near(s.power_w, 119.8f, 0.02f), "power");

  s = ina226_convert(-8000, 9584, -10000, 0, 0.001f);
  expect(near(s.shunt_v, -0.020f, 1e-5f), "neg shunt");
  expect(near(s.current_a, -10.f, 1e-4f), "neg current");
  return 0;
}
