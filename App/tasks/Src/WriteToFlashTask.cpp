#include "WriteToFlashTask.h"
#include "DebugUart.h"
#include "FlashFs.h"
#include "TaskCommon.h"
#include "lfs_util.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
// Set by the console task once littlefs is up
bool mounted = false;

// Appends one line to log.txt through littlefs, then exits. Each boot adds a
// line, so `c log.txt` in the console shows the file surviving resets. (A raw
// flash.write at 0 would land on the littlefs superblock and break the FS.)
void writeToFlashTask(void *) {
  while (!mounted) {
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  static FlashFile log; // own cache: the console task uses `file`
  char line[48];
  const int n = snprintf(line, sizeof line, "Hello, World! tick %lu\n",
                         static_cast<unsigned long>(xTaskGetTickCount()));
  int err = flash_file_open(log, "log.txt",
                            LFS_O_WRONLY | LFS_O_CREAT | LFS_O_APPEND);
  if (err >= 0) {
    err = lfs_file_write(&flash_fs(), &log.file, line, n);
    const int close_err = lfs_file_close(&flash_fs(), &log.file);
    if (err >= 0) {
      err = close_err;
    }
  }
  printf(err < 0 ? "log.txt write failed (%d)\n" : "appended to log.txt (%d)\n",
         err);
  vTaskDelete(nullptr);
}

// ---- Test 10: flash console ----

// Same CRC-32 as zlib.crc32 / tools/flash_dump.py
constexpr uint32_t kCrcInit = 0xFFFFFFFF;
uint32_t crcDone(uint32_t crc) { return crc ^ 0xFFFFFFFF; }

// Not periodic every 256 bytes, so a misplaced page shows up in a dump
uint8_t pattern(uint32_t i) { return static_cast<uint8_t>(i ^ (i >> 8)); }

FlashFile file; // only the console task opens files
uint8_t chunk[256];

void printHelp() {
  printf("\nFlash console (W25Q128 + littlefs)\n");
  printf("i                 chip ID and space used\n");
  printf("l                 list files\n");
  printf("w <name> <bytes>  write a test-pattern file\n");
  printf("c <name>          print a file as text\n");
  printf("d <name>          dump a file as hex (tools/flash_dump.py)\n");
  printf("r <addr> <len>    raw hex dump, ignores the file system\n");
  printf("x <name>          delete a file\n");
  printf("E YES             erase the whole chip and reformat (~40 s)\n");
  printf("h                 this help\n\n");
}

void printHex(const uint8_t *buf, uint32_t n) {
  for (uint32_t i = 0; i < n; ++i) {
    printf("%02X", buf[i]);
  }
  printf("\n");
}

void info(W25Q128 &flash) {
  printf("JEDEC ID %06lX, %lu KB total\n",
         static_cast<unsigned long>(flash.jedec_id()),
         static_cast<unsigned long>(W25Q128::kSize / 1024));
  // Debug: SPI pin state. mode 0=in 1=out 2=AF 3=analog (reset state);
  // out = output latch, in = level read at the pad.
  struct {
    const char *name;
    GPIO_TypeDef *port;
    uint32_t n;
  } const pins[] = {{"PA4 CS  ", GPIOA, 4},
                    {"PA5 SCK ", GPIOA, 5},
                    {"PB4 MISO", GPIOB, 4},
                    {"PB5 MOSI", GPIOB, 5}};
  for (const auto &p : pins) {
    printf("%s mode %lu af %lu out %lu in %lu\n", p.name,
           (p.port->MODER >> (2 * p.n)) & 3U,
           (p.port->AFR[p.n / 8] >> (4 * (p.n % 8))) & 0xFU,
           (p.port->ODR >> p.n) & 1U, (p.port->IDR >> p.n) & 1U);
  }
  if (!mounted) {
    printf("file system not mounted\n");
    return;
  }
  const lfs_ssize_t used = lfs_fs_size(&flash_fs());
  if (used < 0) {
    printf("lfs_fs_size failed (%ld)\n", static_cast<long>(used));
    return;
  }
  printf("%lu KB used\n",
         static_cast<unsigned long>(used * W25Q128::kSectorSize / 1024));
}

void list() {
  lfs_dir_t dir;
  if (lfs_dir_open(&flash_fs(), &dir, "/") < 0) {
    printf("lfs_dir_open failed\n");
    return;
  }
  lfs_info entry;
  while (lfs_dir_read(&flash_fs(), &dir, &entry) > 0) {
    if (entry.type == LFS_TYPE_REG) {
      printf("%10lu  %s\n", static_cast<unsigned long>(entry.size), entry.name);
    }
  }
  lfs_dir_close(&flash_fs(), &dir);
}

void writePattern(const char *name, uint32_t size) {
  int err =
      flash_file_open(file, name, LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC);
  if (err < 0) {
    printf("open failed (%d)\n", err);
    return;
  }
  uint32_t crc = kCrcInit;
  for (uint32_t done = 0; done < size && err >= 0;) {
    const uint32_t n = size - done < sizeof chunk ? size - done : sizeof chunk;
    for (uint32_t i = 0; i < n; ++i) {
      chunk[i] = pattern(done + i);
    }
    crc = lfs_crc(crc, chunk, n);
    err = lfs_file_write(&flash_fs(), &file.file, chunk, n);
    done += n;
  }
  const int close_err = lfs_file_close(&flash_fs(), &file.file);
  if (err < 0 || close_err < 0) {
    printf("write failed (%d, close %d)\n", err, close_err);
    return;
  }
  printf("wrote %s, %lu bytes, crc %08lX\n", name,
         static_cast<unsigned long>(size),
         static_cast<unsigned long>(crcDone(crc)));
}

void dump(const char *name) {
  const int err = flash_file_open(file, name, LFS_O_RDONLY);
  if (err < 0) {
    printf("open failed (%d)\n", err);
    return;
  }
  const lfs_soff_t size = lfs_file_size(&flash_fs(), &file.file);
  printf("BEGIN %s %ld\n", name, static_cast<long>(size));
  uint32_t crc = kCrcInit;
  lfs_ssize_t n;
  while ((n = lfs_file_read(&flash_fs(), &file.file, chunk, 32)) > 0) {
    crc = lfs_crc(crc, chunk, n);
    printHex(chunk, n);
  }
  lfs_file_close(&flash_fs(), &file.file);
  if (n < 0) {
    printf("ERROR read failed (%ld)\n", static_cast<long>(n));
    return;
  }
  printf("END %08lX\n", static_cast<unsigned long>(crcDone(crc)));
}

void cat(const char *name) {
  const int err = flash_file_open(file, name, LFS_O_RDONLY);
  if (err < 0) {
    printf("open failed (%d)\n", err);
    return;
  }
  lfs_ssize_t n;
  while ((n = lfs_file_read(&flash_fs(), &file.file, chunk, sizeof chunk)) >
         0) {
    fwrite(chunk, 1, n, stdout);
  }
  lfs_file_close(&flash_fs(), &file.file);
  if (n < 0) {
    printf("\nERROR read failed (%ld)", static_cast<long>(n));
  }
  printf("\n");
}

void rawDump(W25Q128 &flash, uint32_t addr, uint32_t len) {
  while (len > 0) {
    const uint32_t n = len < 32 ? len : 32;
    if (!flash.read(addr, chunk, n)) {
      printf("read failed at %06lX\n", static_cast<unsigned long>(addr));
      return;
    }
    printf("%06lX ", static_cast<unsigned long>(addr));
    printHex(chunk, n);
    addr += n;
    len -= n;
  }
}

void handleLine(W25Q128 &flash, char *line) {
  while (*line == ' ') {
    ++line;
  }
  const char cmd = line[0];
  char *arg = line + 1;
  while (*arg == ' ') {
    ++arg;
  }
  // First word of arg as the file name; the rest stays after it
  char *rest = arg + strcspn(arg, " ");
  if (*rest) {
    *rest++ = '\0';
  }

  switch (cmd) {
  case '\0':
    return;
  case 'h':
    printHelp();
    return;
  case 'i':
    info(flash);
    return;
  case 'r':
    rawDump(flash, strtoul(arg, nullptr, 0), strtoul(rest, nullptr, 0));
    return;
  case 'E':
    if (strcmp(arg, "YES") != 0) {
      printf("type E YES to erase everything\n");
      return;
    }
    printf("erasing chip...\n");
    mounted = flash_fs_wipe();
    printf("%s\n", mounted ? "erased and formatted" : "wipe FAILED");
    return;
  default:
    break;
  }

  if (!mounted) {
    printf("file system not mounted (try E YES)\n");
    return;
  }
  if (cmd == 'l') {
    list();
  } else if (*arg == '\0') {
    printf("needs a file name, h for help\n");
  } else if (cmd == 'w') {
    writePattern(arg, strtoul(rest, nullptr, 0));
  } else if (cmd == 'c') {
    cat(arg);
  } else if (cmd == 'd') {
    dump(arg);
  } else if (cmd == 'x') {
    const int err = lfs_remove(&flash_fs(), arg);
    printf("%s (%d)\n", err < 0 ? "delete failed" : "deleted", err);
  } else {
    printf("unknown command, h for help\n");
  }
}

void flashConsoleTask(void *argument) {
  W25Q128 &flash = *static_cast<W25Q128 *>(argument);
  const bool up = flash.init();
  printf("Flash init %s (JEDEC ID %06lX)\n", up ? "ok" : "FAILED",
         static_cast<unsigned long>(flash.jedec_id()));
  mounted = up && flash_fs_mount(flash);
  printf("littlefs mount %s\n", mounted ? "ok" : "FAILED");
  printHelp();

  char line[48];
  size_t len = 0;
  while (1) {
    char c;
    if (!debug_uart_getc(c, portMAX_DELAY)) {
      continue;
    }
    if (c == '\r' || c == '\n') {
      if (len > 0) {
        printf("\n");
        line[len] = '\0';
        handleLine(flash, line);
        len = 0;
      }
    } else if (c == '\b' || c == 0x7F) {
      if (len > 0) {
        --len;
        printf("\b \b");
        fflush(stdout);
      }
    } else if (len < sizeof(line) - 1) {
      line[len++] = c;
      printf("%c", c);
      fflush(stdout);
    }
  }
}
} // namespace

TaskHandle_t createWriteToFlashTask() {
  TaskHandle_t handle = nullptr;
  // 1024 words: littlefs needs far more than tasks::STACK_SIZE
  xTaskCreate(writeToFlashTask, "Write to Flash Task", 1024, nullptr,
              tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}

TaskHandle_t createFlashConsoleTask(W25Q128 *flash) {
  TaskHandle_t handle = nullptr;
  // 1536 words: printf plus littlefs's own call depth
  xTaskCreate(flashConsoleTask, "Flash Console", 1536, flash,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
