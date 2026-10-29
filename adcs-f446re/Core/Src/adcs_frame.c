#include "adcs_frame.h"
#include <math.h>
#include <string.h>

uint16_t adcs_crc16(const uint8_t *data, unsigned length) {
  uint16_t crc = 0xffff;
  for (unsigned i = 0; i < length; ++i) {
    crc ^= (uint16_t)data[i] << 8;
    for (unsigned bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                             : (uint16_t)(crc << 1);
    }
  }
  return crc;
}

void adcs_frame_set_crc(uint8_t frame[ADCS_FRAME_LEN]) {
  const uint16_t crc = adcs_crc16(frame, 38);
  frame[38] = (uint8_t)crc;
  frame[39] = (uint8_t)(crc >> 8);
}

bool adcs_frame_valid(const uint8_t frame[ADCS_FRAME_LEN]) {
  if (frame[0] != 0xa5 || frame[2] != 0 || frame[3] != 0 ||
      frame[37] != 0 || (frame[36] & 1u) != 0 ||
      ((uint16_t)frame[38] | ((uint16_t)frame[39] << 8)) != adcs_crc16(frame, 38)) {
    return false;
  }
  for (unsigned offset = 8; offset <= 32; offset += 4) {
    float value;
    memcpy(&value, frame + offset, sizeof value);
    if (!isfinite(value)) return false;
  }
  return true;
}

bool adcs_parser_push(AdcsFrameParser *parser, uint8_t byte,
                      uint8_t out[ADCS_FRAME_LEN]) {
  if (parser->length == 0 && byte != 0xa5) return false;
  parser->buffer[parser->length++] = byte;
  if (parser->length != ADCS_FRAME_LEN) return false;

  if (adcs_frame_valid(parser->buffer)) {
    memcpy(out, parser->buffer, ADCS_FRAME_LEN);
    parser->length = 0;
    return true;
  }
  // A damaged frame may contain the beginning of the next frame.
  unsigned start = 1;
  while (start < ADCS_FRAME_LEN && parser->buffer[start] != 0xa5) ++start;
  parser->length = ADCS_FRAME_LEN - start;
  if (parser->length) memmove(parser->buffer, parser->buffer + start, parser->length);
  return false;
}
