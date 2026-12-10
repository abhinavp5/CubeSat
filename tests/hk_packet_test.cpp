// Runs on a PC. Checks the housekeeping report's bytes and SpaceCAN framing:
//   c++ -std=c++17 -Wall -IApp/drivers/Inc tests/hk_packet_test.cpp -o /tmp/hk && /tmp/hk
// Prints the frames as hex on success.
#undef NDEBUG
#include "HousekeepingPacket.h"
#include <cassert>
#include <cstdio>
#include <cstring>

int main() {
  // Every field distinct, with negative current and angle
  const HouseKeepingData hk{0x01020304, 12000, -250, -123, 513, 42, 3,
                            HK_REDUNDANT_BUS | HK_IMAGE_FAILED};
  uint8_t data[HK_DATA_LEN];
  hk_encode(hk, data);
  const uint8_t want[HK_DATA_LEN] = {0x01, 0x02, 0x03, 0x04, 0x2E,
                                     0xE0, 0xFF, 0x06, 0xFF, 0x85,
                                     0x02, 0x01, 42,   3,    0x81};
  assert(memcmp(data, want, sizeof want) == 0);

  uint8_t packet[3 + HK_DATA_LEN] = {3, 25, HK_REPORT_ID};
  memcpy(packet + 3, data, sizeof data);
  assert(spacecan_frame_count(sizeof packet) == 3);
  uint8_t joined[sizeof packet];
  size_t got = 0;
  for (uint8_t n = 0; n < 3; ++n) {
    uint8_t frame[8];
    assert(spacecan_frame(packet, sizeof packet, n, frame) == 8);
    assert(frame[0] == 2 && frame[1] == n);
    memcpy(joined + got, frame + 2, 6);
    got += 6;
    for (uint8_t b : frame) {
      printf("%02X", b);
    }
    printf("\n");
  }
  assert(memcmp(joined, packet, sizeof packet) == 0);

  // Edges: exactly one full frame, one byte over, and a short packet
  assert(spacecan_frame_count(6) == 1 && spacecan_frame_count(7) == 2);
  uint8_t f[8];
  const uint8_t ping[2] = {17, 2};
  assert(spacecan_frame(ping, 2, 0, f) == 4);
  assert(f[0] == 0 && f[1] == 0 && f[2] == 17 && f[3] == 2);
  assert(spacecan_frame(packet, 7, 1, f) == 3);
  return 0;
}
