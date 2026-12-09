// Fake ADCS master for GIMBAL_TEST_NUMBER 7 (and 6). Sends the 40-byte
// ADCSAttitudeMsg_t frame every 10 ms: SPI mode 0, MSB first, 2 MHz, one
// CS-low per frame. Identity quaternion, so the gimbal targets 0 and holds.
// The G474 prints ok/bad once a second; ok climbing = wiring good.
//
// Wiring (Arduino -> G474):  PCB: SCK->PE2  MOSI->PE6  MISO<-PE5  CS->PE3
//                            Nucleo: SCK->D13  MOSI->D11  MISO<-D12  CS->A2
//                            plus GND. 5 V Arduino: the G474 is 3.3 V, so
//                            level-shift or use a 3.3 V board.
#include <SPI.h>

const uint8_t CS_PIN = 10; // ponytail: change for your board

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

uint16_t crc16(const uint8_t *d, size_t n) {
  uint16_t c = 0xFFFF;
  while (n--) {
    c ^= (uint16_t)(*d++) << 8;
    for (int i = 0; i < 8; i++) c = (c & 0x8000) ? (c << 1) ^ 0x1021 : c << 1;
  }
  return c;
}

Msg m = {};

void setup() {
  Serial.begin(115200);
  pinMode(CS_PIN, OUTPUT);
  digitalWrite(CS_PIN, HIGH);
  SPI.begin();
  // "123456789" -> 0x29B1 is the CCITT-FALSE check value; must match adcs.cpp.
  Serial.println(crc16((const uint8_t *)"123456789", 9) == 0x29B1 ? "crc ok" : "CRC BROKEN");
  m.status = 1;
  m.q[0] = 1.0f;
  // Unused by test 7; test 6 should print "gyro 1000 2000 3000" if offsets match.
  m.gyro[0] = 1.0f;
  m.gyro[1] = 2.0f;
  m.gyro[2] = 3.0f;
}

void loop() {
  m.seq++;
  m.time_ms = millis();
  m.crc = crc16((const uint8_t *)&m, offsetof(Msg, crc));

  uint8_t buf[sizeof m];
  memcpy(buf, &m, sizeof m);
  // 2 MHz: above the real ADCS's 1.33 MHz (170 MHz / 128), so a pass here
  // has margin.
  SPI.beginTransaction(SPISettings(2000000, MSBFIRST, SPI_MODE0));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(buf, sizeof buf); // buf now holds whatever the slave clocked out
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();

  if (m.seq % 100 == 0) {
    Serial.print("sent seq ");
    Serial.println(m.seq);
  }
  delay(10); // CS high gap lets the slave re-arm between frames
}
