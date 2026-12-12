#ifndef GIMBAL_HW_H
#define GIMBAL_HW_H

// The gimbal motors and encoders. Pins come from board_pins.h. Flight and the bench
// tests share these so each motor and encoder is constructed once.

#include "Encoder.h"
#include "ServoMotor.h"
#include "adcs.h"

ServoMotor &motorX();
ServoMotor &motorY();
Encoder &encoderX();
Encoder &encoderY();

void report(const char *what, bool ok); // prints "<what> ok" or "FAILED"

// Inits both motors and encoders, then starts the 1-axis control loop
// (GimbalControlTask.h). `adcs` = nullptr: angles typed over serial. Call once.
void startGimbal(Adcs *adcs);

#endif /* GIMBAL_HW_H */
