#include "flash.h"

#include "task.h"
#include <string.h>

namespace {
// Instructions, datasheet Table 8.1.2
constexpr uint8_t kReadData = 0x03;
constexpr uint8_t kPageProgram = 0x02;
constexpr uint8_t kSectorErase = 0x20;
constexpr uint8_t kChipErase = 0xC7;
constexpr uint8_t kReadStatus1 = 0x05;
constexpr uint8_t kJedecId = 0x9F;
constexpr uint8_t kReleasePowerDown = 0xAB;
constexpr uint8_t kStatusBusy = 0x01;
constexpr uint32_t kExpectedId = 0xEF4018; // Winbond, W25Q128JV-IQ/JQ

// Max times, datasheet Table 9.6, with some margin
constexpr uint32_t kPageProgramMs = 5;    // tPP 3 ms
constexpr uint32_t kSectorEraseMs = 500;  // tSE 400 ms
constexpr uint32_t kChipEraseMs = 250000; // tCE 200 s

struct Lock {
  SemaphoreHandle_t m;
  explicit Lock(SemaphoreHandle_t m) : m{m} {
    xSemaphoreTake(m, portMAX_DELAY);
  }
  ~Lock() { xSemaphoreGive(m); }
};
} // namespace

W25Q128::W25Q128(Pin miso, Pin mosi, Pin sck, Pin cs)
    : spi_{miso, mosi, sck, cs} {}

bool W25Q128::init() {
  if (ready_) {
    return true;
  }
  // 8 MHz (16 MHz PCLK / 2). At 1 MHz the polled transfers were too slow to
  // keep up with the CM4 (queue full). SCK is a bodge wire on the PCB: if
  // the JEDEC ID or the mount fails, try 4 MHz.
  if (!spi_.init(8000000)) {
    return false;
  }
  if (mutex_ == nullptr) {
    mutex_ = xSemaphoreCreateMutex();
    if (mutex_ == nullptr) {
      return false;
    }
  }
  // Wakes the chip if a previous run left it powered down; tRES1 is 3 us,
  // far less than one tick.
  if (!command(kReleasePowerDown)) {
    return false;
  }
  vTaskDelay(1);

  tx_[0] = kJedecId;
  tx_[1] = tx_[2] = tx_[3] = 0;
  if (!spi_.read(tx_, rx_, 4)) {
    return false;
  }
  jedec_id_ = (uint32_t(rx_[1]) << 16) | (uint32_t(rx_[2]) << 8) | rx_[3];
  ready_ = jedec_id_ == kExpectedId;
  return ready_;
}

bool W25Q128::read(uint32_t addr, uint8_t *buf, uint32_t len) {
  if (!ready_ || buf == nullptr || addr > kSize || len > kSize - addr) {
    return false;
  }
  Lock lock{mutex_};
  // SPI drops CS after every call, so each chunk is its own Read Data
  // command, header and data in one buffer.
  while (len > 0) {
    const uint32_t n = len < kPageSize ? len : kPageSize;
    put_addr(kReadData, addr);
    memset(tx_ + 4, 0, n);
    if (!spi_.read(tx_, rx_, static_cast<uint16_t>(4 + n))) {
      return false;
    }
    memcpy(buf, rx_ + 4, n);
    addr += n;
    buf += n;
    len -= n;
  }
  return true;
}

bool W25Q128::write(uint32_t addr, const uint8_t *buf, uint32_t len) {
  if (!ready_ || buf == nullptr || addr > kSize || len > kSize - addr) {
    return false;
  }
  Lock lock{mutex_};
  while (len > 0) {
    const uint32_t n = w25q::page_chunk(addr, len);
    if (!write_enable()) {
      return false;
    }
    put_addr(kPageProgram, addr);
    memcpy(tx_ + 4, buf, n);
    if (!spi_.write(tx_, static_cast<uint16_t>(4 + n)) ||
        !wait_ready(kPageProgramMs, false)) {
      return false;
    }
    addr += n;
    buf += n;
    len -= n;
  }
  return true;
}

bool W25Q128::eraseSector(uint32_t addr) {
  if (!ready_ || addr >= kSize) {
    return false;
  }
  Lock lock{mutex_};
  if (!write_enable()) {
    return false;
  }
  put_addr(kSectorErase, addr);
  return spi_.write(tx_, 4) && wait_ready(kSectorEraseMs, true);
}

bool W25Q128::eraseChip() {
  if (!ready_) {
    return false;
  }
  Lock lock{mutex_};
  return write_enable() && command(kChipErase) &&
         wait_ready(kChipEraseMs, true);
}

bool W25Q128::command(uint8_t cmd) {
  tx_[0] = cmd;
  return spi_.write(tx_, 1);
}

// A page program takes ~0.4 ms, so it spins (yielding to equal-priority
// tasks) instead of sleeping a whole tick per page. Erases sleep.
bool W25Q128::wait_ready(uint32_t timeout_ms, bool sleep) {
  const TickType_t start = xTaskGetTickCount();
  const TickType_t limit = pdMS_TO_TICKS(timeout_ms) + 1;
  uint8_t tx[2] = {kReadStatus1, 0};
  uint8_t rx[2] = {};
  while (true) {
    // Clock first, then status: a task switch between a "busy" read and the
    // clock check made a long-finished page program look timed out (lfs -5).
    const bool late = xTaskGetTickCount() - start > limit;
    if (!spi_.read(tx, rx, 2)) {
      return false;
    }
    if ((rx[1] & kStatusBusy) == 0) {
      return true;
    }
    if (late) {
      return false;
    }
    if (sleep) {
      vTaskDelay(1);
    } else {
      taskYIELD();
    }
  }
}

void W25Q128::put_addr(uint8_t cmd, uint32_t addr) {
  tx_[0] = cmd;
  tx_[1] = static_cast<uint8_t>(addr >> 16);
  tx_[2] = static_cast<uint8_t>(addr >> 8);
  tx_[3] = static_cast<uint8_t>(addr);
}
