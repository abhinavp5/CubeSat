#include "Encoder.h"
#include "ServoMotor.h"

class GimbalAxis {
private:
  ServoMotor &motor_;
  Encoder &encoder_;

public:
  GimbalAxis(ServoMotor &motor, Encoder &encoder);
  bool init();
  bool start();
  void setTarget(float angle_rad);
  void update(const EncoderSample &sample);
};
