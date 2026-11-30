#ifndef IMAGE_LINK_H
#define IMAGE_LINK_H

#include "FreeRTOS.h"
#include "queue.h"
#include <stdint.h>

// ReadFromCameraTask -> WriteToFlashTask. Each image is Start, Data..., End;
// the flash task answers End on `saved` once the file is (or isn't) on flash.
constexpr uint16_t kImageChunk = 512;

struct ImageMsg {
  enum Kind : uint8_t { Start, Data, End } kind;
  bool ok;      // End: CRC matched and every chunk was queued
  uint16_t len; // Data: valid bytes in data
  uint8_t data[kImageChunk];
};

struct ImageLink {
  QueueHandle_t chunks; // camera -> flash
  QueueHandle_t saved;  // flash -> camera, one bool per End
};

// 8 chunks = 4 KB, enough to ride out a 400 ms (worst case) sector erase at
// the CM4's ~50 ms per chunk. Static: ~4 KB would otherwise eat a big piece
// of the 32 KB FreeRTOS heap. Call once before starting the two tasks.
inline ImageLink *image_link() {
  constexpr UBaseType_t depth = 8;
  static StaticQueue_t chunks_q;
  static uint8_t chunks_buf[depth * sizeof(ImageMsg)];
  static StaticQueue_t saved_q;
  static uint8_t saved_buf[sizeof(bool)];
  static ImageLink link{
      xQueueCreateStatic(depth, sizeof(ImageMsg), chunks_buf, &chunks_q),
      xQueueCreateStatic(1, sizeof(bool), saved_buf, &saved_q)};
  return &link;
}

#endif /* IMAGE_LINK_H */
