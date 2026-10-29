// SPI slave stand-in for the ADCS. Matches the STM32 master: mode 0, MSB
// first, 8-bit, NSS pulsed high for one SCK between bytes (SPI1, 1 MHz).
//
// Uno/Nano:  SS=10  MOSI=11  MISO=12  SCK=13
// STM32:     PA4    PA7      PA6      PA5
//
// Wire size is 40 bytes. The master struct is not packed: 2 pad bytes sit
// after sequence_number and 1 sits before crc. Both must stay 0.

#if !defined(__AVR__)
#error "This slave uses the AVR SPI registers (Uno, Nano, Mega)."
#endif

#include <SPI.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

// SPSR/SPDR are I/O addresses 13 and 14 on these chips. The reload asm uses
// those numbers; a 32U4 (Leonardo) will not build.
static_assert(_SFR_MEM_ADDR(SPSR) == 0x2D && _SFR_MEM_ADDR(SPDR) == 0x2E,
              "SPI reload asm is for Uno/Nano/Mega");

struct rx_adcs_packet {
  uint8_t sync;
  uint8_t sequence_number;
  uint8_t pad0[2];
  uint32_t timestamp;
  float quaternion[4]; // w, x, y, z
  float gyro[3];
  uint8_t status;
  uint8_t pad1;
  uint16_t crc;
};

static_assert(sizeof(rx_adcs_packet) == 40, "ADCS SPI frame");
static_assert(offsetof(rx_adcs_packet, crc) == 38, "ADCS CRC offset");

static rx_adcs_packet pkt;
static uint8_t seq;
static volatile uint8_t *ss_pin;
static uint8_t ss_mask;

// Same CRC-16/CCITT-FALSE as Adcs::calculate_crc16_ccitt.
static uint16_t crc16(const uint8_t *data, size_t length) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < length; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (uint8_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

static void build() {
  memset(&pkt, 0, sizeof pkt);
  pkt.sync = 0xA5;
  pkt.sequence_number = ++seq;
  pkt.timestamp = millis();
  // Slow pitch about Y. Roll stays 0, so gimbal X holds and Y tracks.
  // ponytail: gyro stays 0. The motor task only reads the quaternion.
  float pitch = 0.4f * sinf(millis() * 0.0005f);
  pkt.quaternion[0] = cosf(pitch * 0.5f);
  pkt.quaternion[2] = sinf(pitch * 0.5f);
  pkt.crc = crc16(reinterpret_cast<const uint8_t *>(&pkt),
                  sizeof pkt - sizeof pkt.crc);
}

// Byte 0 is already in SPDR. Reload the rest from inside the 1 us NSS pulse.
// ponytail: a C reload misses that window at 1 MHz. A slave with a TX FIFO
// can delete this.
static void shift_rest(uint8_t *p, uint8_t n) {
  uint8_t tmp;
  // 13 = I/O address of SPSR, 14 = SPDR, 7 = SPIF. Decimal, not 0x: old
  // avr-as rejects the hex form. .L label so the branches resolve.
  asm volatile(".Lwait%=: \n\t"
               "sbis 13, 7 \n\t"
               "rjmp .Lwait%= \n\t"
               "in %[tmp], 14 \n\t"
               "ld %[tmp], %a[p]+ \n\t"
               "out 14, %[tmp] \n\t"
               "dec %[n] \n\t"
               "brne .Lwait%= \n\t"
               : [p] "+x"(p), [n] "+r"(n), [tmp] "=&r"(tmp)::"cc", "memory");
}

static bool ss_high() { return *ss_pin & ss_mask; }

void setup() {
  static const uint8_t tv[] = {'1', '2', '3', '4', '5', '6', '7', '8', '9'};
  if (crc16(tv, sizeof tv) != 0x29B1) {
    Serial.begin(115200);
    Serial.println("crc");
    for (;;) {
    }
  }

  pinMode(MISO, OUTPUT);
  pinMode(MOSI, INPUT);
  pinMode(SCK, INPUT);
  pinMode(SS, INPUT_PULLUP);
  ss_pin = portInputRegister(digitalPinToPort(SS));
  ss_mask = digitalPinToBitMask(SS);

  SPCR = _BV(SPE); // slave, mode 0, MSB first
  (void)SPSR;
  (void)SPDR;

  build();
  SPDR = reinterpret_cast<uint8_t *>(&pkt)[0];
}

void loop() {
  while (ss_high()) {
  }
  uint8_t *frame = reinterpret_cast<uint8_t *>(&pkt);
  cli();
  shift_rest(frame + 1, sizeof pkt - 1);
  sei();
  while (!(SPSR & _BV(SPIF))) {
  }
  (void)SPDR;
  while (!ss_high()) {
  }
  build();
  SPDR = frame[0];
}
