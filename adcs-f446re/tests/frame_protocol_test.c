#include "adcs_frame.h"
#include <assert.h>
#include <string.h>

static void make_frame(uint8_t frame[ADCS_FRAME_LEN]) {
  memset(frame, 0, ADCS_FRAME_LEN);
  frame[0] = 0xa5;
  frame[1] = 42;
  frame[8] = 0x00;
  frame[9] = 0x00;
  frame[10] = 0x80;
  frame[11] = 0x3f;
  adcs_frame_set_crc(frame);
}

int main(void) {
  assert(adcs_crc16((const uint8_t *)"123456789", 9) == 0x29b1);
  uint8_t frame[ADCS_FRAME_LEN];
  uint8_t out[ADCS_FRAME_LEN];
  make_frame(frame);
  assert(adcs_frame_valid(frame));

  AdcsFrameParser parser = {0};
  assert(!adcs_parser_push(&parser, 0x19, out));
  for (unsigned i = 0; i < ADCS_FRAME_LEN - 1; ++i)
    assert(!adcs_parser_push(&parser, frame[i], out));
  assert(adcs_parser_push(&parser, frame[ADCS_FRAME_LEN - 1], out));
  assert(memcmp(out, frame, ADCS_FRAME_LEN) == 0);

  uint8_t broken[ADCS_FRAME_LEN];
  memcpy(broken, frame, ADCS_FRAME_LEN);
  broken[5] ^= 0x80;
  // The next frame's sync is already in a damaged candidate window.
  broken[39] = 0xa5;
  for (unsigned i = 0; i < ADCS_FRAME_LEN; ++i)
    assert(!adcs_parser_push(&parser, broken[i], out));
  for (unsigned i = 1; i < ADCS_FRAME_LEN - 1; ++i)
    assert(!adcs_parser_push(&parser, frame[i], out));
  assert(adcs_parser_push(&parser, frame[ADCS_FRAME_LEN - 1], out));
  assert(memcmp(out, frame, ADCS_FRAME_LEN) == 0);

  frame[36] |= 1u;
  adcs_frame_set_crc(frame);
  assert(!adcs_frame_valid(frame));
  assert(((uint16_t)frame[38] | ((uint16_t)frame[39] << 8)) == adcs_crc16(frame, 38));
  return 0;
}
