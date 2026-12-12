#include "ReadFromCameraTask.h"
#include "ImageLink.h"
#include "SpiDriver.h"
#include "TaskCommon.h"
#include "board_pins.h"
#include <cstdint>
#include <cstdio>
#include <cstring>

namespace {

// Protocol (CM4SpiImageCode.py), one chip-select frame each:
//   12 B  "IMG1", size u32 LE, zlib CRC-32 u32 LE
//   512 B chunks, the last one zero padded
//   8 B   the CM4 clocks out "PASS"/"FAIL" + our CRC-32. PASS means the
//         image is saved on flash, so the CM4 may delete its copy.
constexpr uint32_t camera_max_image_size = 12000000; // 12 MB
// The CM4 leaves ~50 ms between frames; a stall this long means it gave up
// mid-image, so drop it and wait for the next header.
constexpr TickType_t camera_frame_timeout = pdMS_TO_TICKS(1000);
// How long the flash task gets to finish the file after the last chunk (close
// + rename took seconds on the 16 MHz CPU). The CM4 waits REPLY_WAIT = 6 s
// before clocking the reply, so the reply must stay armed that long.
constexpr TickType_t camera_save_timeout = pdMS_TO_TICKS(5000);
constexpr TickType_t camera_reply_timeout = pdMS_TO_TICKS(7000);

uint32_t read_u32(const uint8_t *b) {
  return uint32_t(b[0]) | (uint32_t(b[1]) << 8) | (uint32_t(b[2]) << 16) |
         (uint32_t(b[3]) << 24);
}

void write_u32(uint8_t *b, uint32_t v) {
  b[0] = uint8_t(v);
  b[1] = uint8_t(v >> 8);
  b[2] = uint8_t(v >> 16);
  b[3] = uint8_t(v >> 24);
}

// Same CRC-32 as zlib.crc32. Running value starts at 0xFFFFFFFF.
uint32_t crc32_update(uint32_t crc, const uint8_t *bytes, uint32_t size) {
  for (uint32_t i = 0; i < size; ++i) {
    crc ^= bytes[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 1U) ? (crc >> 1) ^ 0xEDB88320U : crc >> 1;
    }
  }
  return crc;
}

bool crc32_check() {
  static constexpr uint8_t hello[] = {'h', 'e', 'l', 'l', 'o'};
  return ~crc32_update(0xFFFFFFFFU, hello, sizeof hello) == 0x3610A686U;
}

void readFromCameraTask(void *arg) {
  ImageLink &link = *static_cast<ImageLink *>(arg);
  if (!crc32_check()) {
    printf("jpeg crc self-check failed\n");
    vTaskDelete(nullptr);
    return;
  }

  SPI camera_spi(CM4_MISO, CM4_MOSI, CM4_SCK, CM4_CS);
  if (!camera_spi.listen()) {
    printf("camera SPI listen failed\n");
    vTaskDelete(nullptr);
    return;
  }

  static uint8_t tx[kImageChunk] = {};
  // The DMA writes straight into msg.data, so a chunk is copied only once,
  // into the queue.
  static ImageMsg msg{};
  uint8_t *const rx = msg.data;
  auto send = [&](ImageMsg::Kind kind, bool ok, uint16_t len,
                  TickType_t wait) {
    msg.kind = kind;
    msg.ok = ok;
    msg.len = len;
    return xQueueSend(link.chunks, &msg, wait) == pdTRUE;
  };

  while (1) {
    // Blocks (not spins) until the CM4 sends a frame.
    if (!camera_spi.slave_transfer(tx, rx, 12, portMAX_DELAY)) {
      vTaskDelay(1); // short frame (driver already reset); never spin
      continue;
    }
    const uint32_t image_size = read_u32(rx + 4);
    const uint32_t expected = read_u32(rx + 8);
    if (std::memcmp(rx, "IMG1", 4) != 0 || image_size == 0 ||
        image_size > camera_max_image_size) {
      // Mid-image chunk or garbage: the rest of that frame is in the FIFO.
      camera_spi.slave_reset();
      continue;
    }

    xQueueReset(link.saved); // drop a result that came after its timeout
    // A full queue means flash fell behind: fail the image (the CM4 resends)
    // but keep clocking chunks so the SPI stays in step with the CM4.
    bool queued = send(ImageMsg::Start, false, 0, pdMS_TO_TICKS(100));
    uint32_t crc = 0xFFFFFFFFU;
    uint32_t got = 0;
    bool spi_ok = true;
    while (got < image_size) {
      if (!camera_spi.slave_transfer(tx, rx, kImageChunk,
                                     camera_frame_timeout)) {
        spi_ok = false;
        break;
      }
      uint32_t n = image_size - got;
      if (n > kImageChunk) {
        n = kImageChunk;
      }
      crc = crc32_update(crc, rx, n);
      queued = queued && send(ImageMsg::Data, false, n, 0);
      got += n;
    }
    const uint32_t actual = ~crc;
    const bool crc_ok = spi_ok && got == image_size && actual == expected;
    const bool keep = crc_ok && queued;
    // Always send End: End{false} makes the flash task delete the partial file.
    bool saved = false;
    if (send(ImageMsg::End, keep, 0, pdMS_TO_TICKS(100)) && keep) {
      bool result = false;
      saved = xQueueReceive(link.saved, &result, camera_save_timeout) ==
                  pdTRUE &&
              result;
    }
    const bool pass = keep && saved;
    if (spi_ok) {
      std::memcpy(tx, pass ? "PASS" : "FAIL", 4);
      write_u32(tx + 4, actual);
      if (!camera_spi.slave_transfer(tx, rx, 8, camera_reply_timeout)) {
        spi_ok = false;
      }
      std::memset(tx, 0, 8);
    }
    printf("SPI JPEG %s: %lu bytes CRC32=%08lX expected=%08lX%s%s%s\n",
           (pass && spi_ok) ? "PASS" : "FAIL", static_cast<unsigned long>(got),
           static_cast<unsigned long>(actual),
           static_cast<unsigned long>(expected), spi_ok ? "" : " (spi)",
           queued ? "" : " (queue full)",
           keep && !saved ? " (not saved)" : "");
  }
}
} // namespace

TaskHandle_t createReadFromCameraTask(ImageLink *link) {
  TaskHandle_t handle = nullptr;
  // 1024 words: printf plus the HAL transfer. Above the gimbal and flash
  // tasks (+2): it must re-arm the DMA within the CM4's 50 ms gap, and at
  // 16 MHz those tasks starved it, so a chunk started mid-arm (FAIL (spi)).
  // It blocks between chunks; the CRC is ~2 ms per 512 B.
  xTaskCreate(readFromCameraTask, "Read from Camera Task", 1024, link,
              tasks::DEFAULT_PRIORITY + 3, &handle);
  return handle;
}
