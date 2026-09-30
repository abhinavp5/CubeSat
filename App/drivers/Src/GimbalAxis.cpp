#include "GimbalAxis.h"
#include "Endcoder.h"
#include "ServoMotor.h"

GimbalAxis::GimbalAxis(ServoMotor &motor, Encoder &encoder) {}

void GimbalAxis::setTarget(float angle_rad) {};
void GimbalAxis::update(const EncoderSample &sample) {};
