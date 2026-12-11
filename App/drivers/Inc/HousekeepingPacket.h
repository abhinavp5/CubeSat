#ifndef HOUSEKEEPING_PACKET_H
#define HOUSEKEEPING_PACKET_H

// The housekeeping report (REP 3,25) and SpaceCAN frame splitting. Plain C++,
// no FreeRTOS or HAL, so tests/hk_packet_test.cpp runs it on a PC.
//
// The HAB spec leaves the report's contents to each board. This layout is also
// described for the OBC in tools/services_pentacube.json: change both together.

#include <cstddef>
#include <cstdint>

// On the wire: these fields in this order, big-endian, no padding.
struct HouseKeepingData {
  uint32_t uptime_s;        // goes back to 0 when the board resets
  uint16_t bus_mv;          // INA226 U13: CM4 5V rail (board_pins.h)
  int16_t current_ma;       // INA226, signed
  int16_t gimbal_ddeg;      // offset from home, 0.1 deg
  uint16_t images_saved;    // since boot
  uint8_t storage_used_pct; // 0-100
  uint8_t gimbal_state;     // 0 off, 1 running, 2 paused, 3 fault
  uint8_t flags;            // HK_*
};

constexpr uint8_t HK_REDUNDANT_BUS = 1u << 0;
constexpr uint8_t HK_OVERCURRENT = 1u << 1;
constexpr uint8_t HK_STORAGE_FULL = 1u << 2;
constexpr uint8_t HK_GIMBAL_FAULT = 1u << 3;
constexpr uint8_t HK_INA226_FAIL = 1u << 4;
constexpr uint8_t HK_NO_ADCS = 1u << 5; // no valid frame in the last second
constexpr uint8_t HK_NO_FLASH = 1u << 6;
constexpr uint8_t HK_IMAGE_FAILED = 1u << 7; // the last image wasn't saved

constexpr uint8_t HK_REPORT_ID = 1;
constexpr size_t HK_DATA_LEN = 15;

inline void hk_encode(const HouseKeepingData &hk, uint8_t (&out)[HK_DATA_LEN]) {
  size_t i = 0;
  auto put = [&](uint32_t v, int bytes) {
    while (bytes-- > 0) {
      out[i++] = static_cast<uint8_t>(v >> (8 * bytes));
    }
  };
  put(hk.uptime_s, 4);
  put(hk.bus_mv, 2);
  put(static_cast<uint16_t>(hk.current_ma), 2);
  put(static_cast<uint16_t>(hk.gimbal_ddeg), 2);
  put(hk.images_saved, 2);
  put(hk.storage_used_pct, 1);
  put(hk.gimbal_state, 1);
  put(hk.flags, 1);
}

// ---- LibreCube SpaceCAN packets ----
// A packet is [service, subtype, data...], sent as CAN frames of
// [frames - 1, frame index, up to 6 packet bytes].
constexpr size_t SPACECAN_HEADER_LEN = 2;
constexpr size_t SPACECAN_FRAME_DATA = 6;

inline uint8_t spacecan_frame_count(size_t packet_len) {
  return packet_len == 0 ? 1
                         : static_cast<uint8_t>(
                               (packet_len + SPACECAN_FRAME_DATA - 1) /
                               SPACECAN_FRAME_DATA);
}

// Fills `out` with frame `n` of the packet and returns the frame's length.
// n must be below spacecan_frame_count(packet_len).
inline uint8_t spacecan_frame(const uint8_t *packet, size_t packet_len,
                              uint8_t n, uint8_t (&out)[8]) {
  out[0] = spacecan_frame_count(packet_len) - 1;
  out[1] = n;
  uint8_t len = SPACECAN_HEADER_LEN;
  for (size_t i = n * SPACECAN_FRAME_DATA; i < packet_len && len < 8; ++i) {
    out[len++] = packet[i];
  }
  return len;
}

#endif /* HOUSEKEEPING_PACKET_H */
