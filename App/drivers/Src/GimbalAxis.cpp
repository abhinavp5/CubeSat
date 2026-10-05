#include "GimbalAxis.h"
#include "Encoder.h"
#include "ServoMotor.h"

GimbalAxis::GimbalAxis(ServoMotor &motor, Encoder &encoder)
    : motor_{motor}, encoder_{encoder} {}

void GimbalAxis::setTarget(float angle_rad) {};
void GimbalAxis::update(const EncoderSample &sample) {};
