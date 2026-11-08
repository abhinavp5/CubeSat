#ifndef FLASH_H
#define FLASH_H

#include <stdint.h>

namespace w25q {
constexpr uint32_t kPageSize = 256;
constexpr uint32_t kSectorSize = 4096;
constexpr uint32_t kSize = 16u * 1024 * 1024; // 128 Mbit

// Page Program (datasheet 8.2.13) wraps to the start of the page instead of
// crossing into the next one, so a write is split at every 256 B page edge.
// Returns how many bytes of `len` fit in the page that `addr` is in.
inline uint32_t page_chunk(uint32_t addr, uint32_t len) {
  const uint32_t room = kPageSize - addr % kPageSize;
  return len < room ? len : room;
}
} // namespace w25q

#ifndef W25Q128_HOST_TEST
#include "FreeRTOS.h"
#include "SpiDriver.h"
#include "semphr.h"

// Winbond W25Q128JV, 16 MB SPI NOR flash, standard SPI (mode 0).
// All calls are blocking and must come from a task (they wait on a mutex
// and on the chip's BUSY bit).
class W25Q128 {
public:
  static constexpr uint32_t kPageSize = w25q::kPageSize;
  static constexpr uint32_t kSectorSize = w25q::kSectorSize;
  static constexpr uint32_t kSize = w25q::kSize;

  // Only claims the pins; safe before the clocks are set up.
  W25Q128(Pin miso, Pin mosi, Pin sck, Pin cs);

  // SPI at 1 MHz (debug; 8 MHz is the fastest from the 16 MHz PCLK), wake
  // from power-down, and
  // check the JEDEC ID is EF 40 18.
  bool init();
  uint32_t jedec_id() const { return jedec_id_; }

  bool read(uint32_t addr, uint8_t *buf, uint32_t len);
  // Any length, any alignment. Flash can only clear bits, so the range must
  // be erased (all 0xFF) first.
  bool write(uint32_t addr, const uint8_t *buf, uint32_t len);
  bool eraseSector(uint32_t addr); // the 4 KB sector containing addr
  bool eraseChip();                // 40 s typical, 200 s max (Table 9.6)

private:
  SPI spi_;
  SemaphoreHandle_t mutex_ = nullptr;
  bool ready_ = false;
  uint32_t jedec_id_ = 0;
  // 1 command byte + 3 address bytes + one page
  uint8_t tx_[4 + kPageSize];
  uint8_t rx_[4 + kPageSize];

  bool command(uint8_t cmd);
  bool write_enable() { return command(0x06); }
  bool wait_ready(uint32_t timeout_ms, bool sleep);
  void put_addr(uint8_t cmd, uint32_t addr);
};
#endif

#endif /* FLASH_H */
