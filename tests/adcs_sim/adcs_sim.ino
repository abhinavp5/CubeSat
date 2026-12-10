// ADCS stand-in for GIMBAL_TEST_NUMBER 6 and 7. Reads the MPU6050 and clocks
// the same 40-byte ADCSAttitudeMsg_t frame every 10 ms: SPI mode 0, MSB
// first, 2 MHz, one CS-low per frame. Quaternion is roll/pitch only (yaw
// fixed at 0); gyro is rad/s. The G474 prints ok/bad once a second.
//
// Wiring (Arduino -> G474):  PCB: SCK->PE2  MOSI->PE6  CS->ADCS_CS in board_pins.h
//                            Nucleo: SCK->D13  MOSI->D11  CS->A2
//                            plus GND. No MISO: the G474 never replies. 5 V Arduino: the G474 is 3.3 V, so
//                            level-shift or use a 3.3 V board.
// MPU6050 on I2C: SDA->A4  SCL->A5  AD0 low (addr 0x68)  plus 3V3/5V and GND.
#include <SPI.h>
#include <Wire.h>

const uint8_t CS_PIN = 10; // ponytail: change for your board
const uint8_t MPU = 0x68;
// Flip a sign if that gimbal axis runs away from the tilt.
const int8_t AX = 1, AY = 1, AZ = 1;
const int8_t GX = 1, GY = 1, GZ = 1;
// ±250 dps default: 131 LSB per deg/s, out as rad/s.
const float GYRO_SCALE = (PI / 180.0f) / 131.0f;
const float ACCEL_MIX = 0.02f; // ponytail: complementary. Madgwick if yaw matters.

struct __attribute__((packed)) Msg {
  uint16_t seq;
  uint8_t status; // bit 0 = VALID
  uint8_t reserved;
  uint32_t time_ms;
  float q[4]; // w, x, y, z
  float gyro[3];
  uint16_t crc; // CRC-16/CCITT-FALSE over bytes 0-35
  uint8_t pad[2]; // ADCS struct isn't packed: sizeof is 40 on the ARM side
};
static_assert(sizeof(Msg) == 40, "frame must be 40 bytes");

Msg m = {};
float roll, pitch;
int16_t bias[3];
uint32_t last_ms;

uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

bool mpuRead(uint8_t reg, uint8_t *out, uint8_t n) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU, n) != n) return false;
  for (uint8_t i = 0; i < n; i++) out[i] = Wire.read();
  return true;
}

bool mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

// ZYX quaternion, yaw = 0. Same extraction as quatToEuler (GimbalControlTask).
void quatFromRP(float r, float p, float q[4]) {
  float cr = cos(r * 0.5f), sr = sin(r * 0.5f);
  float cp = cos(p * 0.5f), sp = sin(p * 0.5f);
  q[0] = cp * cr;
  q[1] = cp * sr;
  q[2] = sp * cr;
  q[3] = -sp * sr;
}

void extractRP(const float q[4], float *r, float *p) {
  *r = atan2(2.f * (q[0] * q[1] + q[2] * q[3]),
             1.f - 2.f * (q[1] * q[1] + q[2] * q[2]));
  float s = 2.f * (q[0] * q[2] - q[3] * q[1]);
  if (s > 1.f) s = 1.f;
  if (s < -1.f) s = -1.f;
  *p = asin(s);
}

bool tiltCheck() {
  float q[4], r, p;
  quatFromRP(0.3f, -0.2f, q);
  extractRP(q, &r, &p);
  return fabs(r - 0.3f) < 1e-3f && fabs(p + 0.2f) < 1e-3f;
}

// raw[0..2] accel, raw[4..6] gyro. Index 3 is temperature.
bool sample(int16_t raw[7]) {
  uint8_t b[14];
  if (!mpuRead(0x3B, b, 14)) return false;
  for (uint8_t i = 0; i < 7; i++) raw[i] = (b[2 * i] << 8) | b[2 * i + 1];
  return true;
}

void accelAngles(const int16_t raw[7], float *r, float *p) {
  float ax = AX * raw[0], ay = AY * raw[1], az = AZ * raw[2];
  *r = atan2(ay, az);
  *p = atan2(-ax, sqrt(ay * ay + az * az));
}

void setup() {
  Serial.begin(115200);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin();
  Wire.begin();
  Wire.setClock(400000);
  // "123456789" -> 0x29B1 is the CCITT-FALSE check value; must match adcs.cpp.
  Serial.println(crc16((const uint8_t *)"123456789", 9) == 0x29B1 ? "crc ok" : "CRC BROKEN");
  Serial.println(tiltCheck() ? "tilt ok" : "TILT BROKEN");

  uint8_t id = 0;
  if (!mpuRead(0x75, &id, 1) || id != 0x68 || !mpuWrite(0x6B, 0x00) || !mpuWrite(0x1A, 0x03)) {
    Serial.println("no mpu");
    m.status = 0;
    m.q[0] = 1.f;
    return;
  }
  delay(50); // gyro settles after waking
  // ponytail: one bias capture at boot. Hold the board still. Recapture if it drifts.
  int32_t sum[3] = {};
  for (uint8_t n = 0; n < 64; n++) {
    int16_t raw[7];
    if (!sample(raw)) {
      Serial.println("no mpu");
      m.status = 0;
      m.q[0] = 1.f;
      return;
    }
    sum[0] += raw[4];
    sum[1] += raw[5];
    sum[2] += raw[6];
    delay(5);
  }
  bias[0] = sum[0] / 64;
  bias[1] = sum[1] / 64;
  bias[2] = sum[2] / 64;

  int16_t raw[7];
  sample(raw);
  accelAngles(raw, &roll, &pitch);
  quatFromRP(roll, pitch, m.q);
  m.status = 1;
  last_ms = millis();
  Serial.print("mpu ok bias ");
  Serial.print(bias[0]);
  Serial.print(' ');
  Serial.print(bias[1]);
  Serial.print(' ');
  Serial.println(bias[2]);
}

void loop() {
  uint32_t now = millis();
  float dt = (now - last_ms) * 0.001f;
  last_ms = now;
  if (dt <= 0.f || dt > 0.05f) dt = 0.01f;

  int16_t raw[7];
  if (sample(raw)) {
    m.status = 1;
    float gx = GX * (raw[4] - bias[0]) * GYRO_SCALE;
    float gy = GY * (raw[5] - bias[1]) * GYRO_SCALE;
    float gz = GZ * (raw[6] - bias[2]) * GYRO_SCALE;
    float ra, pa;
    accelAngles(raw, &ra, &pa);
    roll = (1.f - ACCEL_MIX) * (roll + gx * dt) + ACCEL_MIX * ra;
    pitch = (1.f - ACCEL_MIX) * (pitch + gy * dt) + ACCEL_MIX * pa;
    quatFromRP(roll, pitch, m.q);
    m.gyro[0] = gx;
    m.gyro[1] = gy;
    m.gyro[2] = gz;
  } else {
    m.status = 0; // G474 drops the frame instead of steering on a stale one
  }

  m.seq++;
  m.time_ms = now;
  m.crc = crc16((const uint8_t *)&m, offsetof(Msg, crc));

  uint8_t buf[sizeof m];
  memcpy(buf, &m, sizeof m);
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(buf, sizeof buf);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();

  // Every 5th frame (~20 Hz). Printing a float every 10 ms stalls the SPI gap.
  if (m.seq % 5 == 0) {
    Serial.print("seq ");
    Serial.print(m.seq);
    Serial.print(" roll ");
    Serial.print(roll, 3);
    Serial.print(" pitch ");
    Serial.println(pitch, 3);
  }

  uint32_t spent = millis() - now;
  if (spent < 10) delay(10 - spent); // CS high gap lets the slave re-arm
}
