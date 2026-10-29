#ifndef ADCS_FRAME_H
#define ADCS_FRAME_H

#include <stdbool.h>
#include <stdint.h>

#define ADCS_FRAME_LEN 40u

typedef struct {
  uint8_t buffer[ADCS_FRAME_LEN];
  unsigned length;
} AdcsFrameParser;

uint16_t adcs_crc16(const uint8_t *data, unsigned length);
void adcs_frame_set_crc(uint8_t frame[ADCS_FRAME_LEN]);
bool adcs_frame_valid(const uint8_t frame[ADCS_FRAME_LEN]);
bool adcs_parser_push(AdcsFrameParser *parser, uint8_t byte,
                      uint8_t out[ADCS_FRAME_LEN]);

#endif
