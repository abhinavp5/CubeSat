#ifndef GIMBAL_HW_H
#define GIMBAL_HW_H

// The two gimbal axes. Pins come from board_pins.h. Flight and the bench
// tests share these so each motor and encoder is constructed once.

#include "GimbalAxis.h"

ServoMotor &motorX();
ServoMotor &motorY();
Encoder &encoderX();
Encoder &encoderY();

void report(const char *what, bool ok);

// Inits both axes, then starts one GimbalAxisTask each. Call once, before
// those tasks run.
void startGimbalAxes(GimbalAxis::Mode mode);

#endif /* GIMBAL_HW_H */
