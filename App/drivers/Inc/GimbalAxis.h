#include "Encoder.h"
#include "ServoMotor.h"

class GimbalAxis {
private:
  ServoMotor &motor_;
  Encoder &encoder_;

public:
  GimbalAxis(ServoMotor &motor, Encoder &encoder);
  void setTarget(float angle_rad);
  void update(const EncoderSample & sample);
};
