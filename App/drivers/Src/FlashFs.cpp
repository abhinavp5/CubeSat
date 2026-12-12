#include "FlashFs.h"

#include "semphr.h"
#include <string.h>

namespace {
W25Q128 *flash_ = nullptr;
SemaphoreHandle_t mutex_ = nullptr;
lfs_t lfs_;
uint8_t read_buf_[kFlashFsCacheSize];
uint8_t prog_buf_[kFlashFsCacheSize];
// 8 blocks per byte: 512 B covers all 4096 blocks, so one scan (lfs_fs_gc at
// boot) finds every free block and none runs mid-image
uint8_t lookahead_buf_[W25Q128::kSize / W25Q128::kSectorSize / 8];

uint32_t addr(lfs_block_t block, lfs_off_t off) {
  return block * W25Q128::kSectorSize + off;
}

int bd_read(const lfs_config *, lfs_block_t block, lfs_off_t off, void *buf,
            lfs_size_t size) {
  return flash_->read(addr(block, off), static_cast<uint8_t *>(buf), size)
             ? 0
             : LFS_ERR_IO;
}

int bd_prog(const lfs_config *, lfs_block_t block, lfs_off_t off,
            const void *buf, lfs_size_t size) {
  return flash_->write(addr(block, off), static_cast<const uint8_t *>(buf),
                       size)
             ? 0
             : LFS_ERR_IO;
}

int bd_erase(const lfs_config *, lfs_block_t block) {
  return flash_->eraseSector(addr(block, 0)) ? 0 : LFS_ERR_IO;
}

int bd_sync(const lfs_config *) { return 0; } // writes complete before return

int bd_lock(const lfs_config *) {
  return xSemaphoreTake(mutex_, portMAX_DELAY) == pdTRUE ? 0 : LFS_ERR_IO;
}

int bd_unlock(const lfs_config *) {
  xSemaphoreGive(mutex_);
  return 0;
}

lfs_config make_config() {
  lfs_config c{};
  c.read = bd_read;
  c.prog = bd_prog;
  c.erase = bd_erase;
  c.sync = bd_sync;
  c.lock = bd_lock;
  c.unlock = bd_unlock;
  c.read_size = 16;
  c.prog_size = W25Q128::kPageSize;
  c.block_size = W25Q128::kSectorSize;
  c.block_count = W25Q128::kSize / W25Q128::kSectorSize;
  c.block_cycles = 500; // wear leveling; the chip is rated 100k erases
  c.cache_size = kFlashFsCacheSize;
  c.lookahead_size = sizeof lookahead_buf_;
  c.read_buffer = read_buf_;
  c.prog_buffer = prog_buf_;
  c.lookahead_buffer = lookahead_buf_;
  return c;
}
const lfs_config cfg_ = make_config();
} // namespace

bool flash_fs_mount(W25Q128 &flash) {
  flash_ = &flash;
  if (mutex_ == nullptr) {
    mutex_ = xSemaphoreCreateMutex();
    if (mutex_ == nullptr) {
      return false;
    }
  }
  const int err = lfs_mount(&lfs_, &cfg_);
  if (err == 0) {
    return true;
  }
  // Format only a blank or corrupt chip. An I/O error (a timed-out transfer)
  // must not wipe the saved images.
  return err == LFS_ERR_CORRUPT && lfs_format(&lfs_, &cfg_) == 0 &&
         lfs_mount(&lfs_, &cfg_) == 0;
}

lfs_t &flash_fs() { return lfs_; }

bool flash_fs_wipe() {
  lfs_unmount(&lfs_);
  return flash_->eraseChip() && lfs_format(&lfs_, &cfg_) == 0 &&
         lfs_mount(&lfs_, &cfg_) == 0;
}

int flash_file_open(FlashFile &f, const char *path, int flags) {
  memset(&f.cfg, 0, sizeof f.cfg);
  f.cfg.buffer = f.buf;
  return lfs_file_opencfg(&lfs_, &f.file, path, flags, &f.cfg);
}
