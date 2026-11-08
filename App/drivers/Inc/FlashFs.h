#ifndef FLASH_FS_H
#define FLASH_FS_H

#include "flash.h"
#include "lfs.h"

// littlefs on the W25Q128: 4096 blocks of 4 KB (one erase sector each).
// Every lfs_* call is serialized by a mutex (LFS_THREADSAFE), so several
// tasks can use the file system.
constexpr lfs_size_t kFlashFsCacheSize = W25Q128::kPageSize;

// Mounts, or formats then mounts if the chip has no file system yet.
// `flash` must already be init()ed and must outlive the file system.
bool flash_fs_mount(W25Q128 &flash);
lfs_t &flash_fs();
// Unmount, erase the whole chip, format and mount again. Takes ~40 s.
// Not locked: no other task may touch the file system meanwhile.
bool flash_fs_wipe();

// LFS_NO_MALLOC: littlefs can't allocate a file's cache, so it lives here.
// Keep the FlashFile alive (static or on a big enough stack) until closed.
struct FlashFile {
  lfs_file_t file;
  lfs_file_config cfg;
  uint8_t buf[kFlashFsCacheSize];
};
// lfs_file_opencfg with the FlashFile's buffer. Returns an LFS_ERR_* (< 0)
// or 0. Use the usual lfs_file_read/write/close on f.file afterwards.
int flash_file_open(FlashFile &f, const char *path, int flags);

#endif /* FLASH_FS_H */
