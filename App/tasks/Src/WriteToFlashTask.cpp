#include "WriteToFlashTask.h"
#include "DebugUart.h"
#include "FlashFs.h"
#include "GimbalControlTask.h"
#include "TaskCommon.h"
#include "adcs.h"
#include "lfs_util.h"
#include <atomic>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {
// Set once littlefs is up (by the image writer, or by the test 10 console)
std::atomic<bool> mounted{false};

// ---- Image writer: JPEGs from ReadFromCameraTask (ImageLink.h) ----

// For flash_status()
constexpr uint32_t kBlocks = W25Q128::kSize / W25Q128::kSectorSize;
std::atomic<uint32_t> used_blocks{0};
std::atomic<uint16_t> images_saved{0};
std::atomic<bool> storage_full{false};
std::atomic<bool> last_image_failed{false};

struct WriterArgs {
  W25Q128 *flash;
  ImageLink *link;
  const Adcs *adcs;
};

// Images are written here and renamed to imgNNNN.jpg only once the CRC has
// passed, so a reset or a bad transfer never leaves a broken .jpg behind.
// A JPEG's first chunk also gets a COM comment (formatShot) so the pose
// stays in the file.
constexpr const char *kTmpImage = "img.tmp";

// Next imgNNNN.jpg not on flash. Carries on from the last one used, so only
// the first call walks past the files already there.
void nextImageName(char (&name)[16]) {
  static unsigned index = 0;
  lfs_info info;
  for (;; ++index) {
    snprintf(name, sizeof name, "img%04u.jpg", index);
    if (lfs_stat(&flash_fs(), name, &info) < 0) {
      return;
    }
  }
}

// gx/gy: 0.1 deg from home. q: w,x,y,z x1000. r: gyro rad/s x1000.
struct ShotNote {
  uint32_t up_ms;
  int gx_ddeg;
  int gy_ddeg;
  unsigned state;
  bool adcs;
  int q[4];
  int rate[3];
  uint32_t at_ms;
};

ShotNote captureShot(const Adcs *adcs) {
  ShotNote m{};
  m.up_ms = static_cast<uint32_t>(xTaskGetTickCount() * portTICK_PERIOD_MS);
  const GimbalStatus g = gimbal_status();
  m.gx_ddeg = static_cast<int>(lroundf(g.angle_deg * 10.0f));
  m.gy_ddeg = static_cast<int>(lroundf(g.angle_y_deg * 10.0f));
  m.state = g.state;
  ADCSsample s;
  if (adcs != nullptr && adcs->latest(s)) {
    m.adcs = true;
    for (int i = 0; i < 4; ++i) {
      m.q[i] = static_cast<int>(lroundf(s.quaternion[i] * 1000.0f));
    }
    for (int i = 0; i < 3; ++i) {
      m.rate[i] = static_cast<int>(lroundf(s.gyro[i] * 1000.0f));
    }
    m.at_ms = s.timestamp;
  }
  return m;
}

int formatShot(char *buf, size_t cap, const ShotNote &m) {
  int n = snprintf(buf, cap, "v1 up_ms=%lu gx_ddeg=%d gy_ddeg=%d st=%u",
                   static_cast<unsigned long>(m.up_ms), m.gx_ddeg, m.gy_ddeg,
                   m.state);
  if (n < 0 || static_cast<size_t>(n) >= cap) {
    return -1;
  }
  if (!m.adcs) {
    return n;
  }
  const int n2 =
      snprintf(buf + n, cap - static_cast<size_t>(n),
               " qw=%d qx=%d qy=%d qz=%d rx=%d ry=%d rz=%d at_ms=%lu", m.q[0],
               m.q[1], m.q[2], m.q[3], m.rate[0], m.rate[1], m.rate[2],
               static_cast<unsigned long>(m.at_ms));
  if (n2 < 0 || static_cast<size_t>(n + n2) >= cap) {
    return -1;
  }
  return n + n2;
}

// JPEG COM segment right after SOI. Returns the output length, or 0 if `in`
// is not a JPEG (caller writes `in` unchanged). `out` holds len+4+comment_len.
uint32_t jpegAttachComment(uint8_t *out, const uint8_t *in, uint32_t len,
                           const char *comment, uint16_t comment_len) {
  if (len < 2 || in[0] != 0xFF || in[1] != 0xD8) {
    return 0;
  }
  out[0] = 0xFF;
  out[1] = 0xD8;
  out[2] = 0xFF;
  out[3] = 0xFE;
  const uint16_t seglen = static_cast<uint16_t>(comment_len + 2);
  out[4] = static_cast<uint8_t>(seglen >> 8);
  out[5] = static_cast<uint8_t>(seglen);
  memcpy(out + 6, comment, comment_len);
  memcpy(out + 6 + comment_len, in + 2, len - 2);
  return len + 4 + comment_len;
}

bool jpegCommentSelfCheck() {
  const uint8_t in[] = {0xFF, 0xD8, 0x11, 0x22};
  uint8_t out[16];
  const uint8_t want[] = {0xFF, 0xD8, 0xFF, 0xFE, 0x00, 0x04,
                          'h',  'i',  0x11, 0x22};
  return jpegAttachComment(out, in, 4, "hi", 2) == sizeof want &&
         memcmp(out, want, sizeof want) == 0 &&
         jpegAttachComment(out, in + 2, 2, "hi", 2) == 0;
}

void writeToFlashTask(void *arg) {
  const WriterArgs &args = *static_cast<WriterArgs *>(arg);
  mounted = args.flash->init() && flash_fs_mount(*args.flash);
  printf("image flash %s (JEDEC ID %06lX)\n", mounted ? "mounted" : "mount FAILED",
         static_cast<unsigned long>(args.flash->jedec_id()));
  if (mounted) {
    // Once, then counted per image: this walks every file and holds the file
    // system lock, so it is too slow to repeat while images arrive.
    const lfs_ssize_t used = lfs_fs_size(&flash_fs());
    used_blocks = used > 0 ? static_cast<uint32_t>(used) : 0;
    // Find the free blocks now, not on an image's first write: that scan
    // walks every file (2.8 s with ~1.5 MB stored) and the 8-chunk queue
    // overflowed. The lookahead covers the whole chip, so it lasts until
    // nearly every free block has been used.
    const int gc = lfs_fs_gc(&flash_fs());
    if (gc < 0) {
      printf("flash gc failed (%d)\n", gc);
    }
    // Walk past the saved imgNNNN.jpg now: one lfs_stat each, which added
    // seconds to the first image's save.
    char first[16];
    nextImageName(first);
  }

  static FlashFile img; // own cache: the console task uses `file`
  static ImageMsg msg;
  static uint8_t framed[kImageChunk + 4 + 256];
  static char note[256];
  bool open = false;
  int err = 0; // first error of the current image
  uint32_t image_bytes = 0;
  bool stamp = false;   // next Data chunk is the start of this JPEG
  bool stamped = false; // COM comment made it into the file
  int note_len = 0;
  const bool comments_ok = jpegCommentSelfCheck();
  if (!comments_ok) {
    printf("jpeg comment self-check failed\n");
  }
  // The next image's file is opened ahead of time (at boot and after each
  // End): the open took 0.3-8 s here (metadata commits on a starved 16 MHz
  // CPU), and done at Start it filled the 8-chunk queue before the first
  // write. `fresh` = opened and nothing written yet.
  bool fresh = false;
  auto openTmp = [&] {
    err = mounted ? flash_file_open(img, kTmpImage,
                                    LFS_O_WRONLY | LFS_O_CREAT | LFS_O_TRUNC)
                  : LFS_ERR_IO;
    open = fresh = err >= 0;
    image_bytes = 0;
  };
  openTmp();
  while (1) {
    if (xQueueReceive(args.link->chunks, &msg, portMAX_DELAY) != pdTRUE) {
      continue;
    }
    // TEMP timing: which step stalls the writer past the 8-chunk queue
    struct SlowStep {
      TickType_t t0 = xTaskGetTickCount();
      uint8_t kind;
      const uint32_t &bytes;
      ~SlowStep() {
        const TickType_t dt = xTaskGetTickCount() - t0;
        if (dt > pdMS_TO_TICKS(40)) {
          printf("slow %s %lu ms at %lu B\n",
                 kind == 0 ? "start" : kind == 1 ? "write" : "end",
                 static_cast<unsigned long>(dt),
                 static_cast<unsigned long>(bytes));
        }
      }
    } slow{xTaskGetTickCount(), msg.kind, image_bytes};
    if (msg.kind == ImageMsg::Start) {
      if (open && !fresh) { // previous image never got its End
        lfs_file_close(&flash_fs(), &img.file);
        lfs_remove(&flash_fs(), kTmpImage);
        open = false;
      }
      if (open) {
        err = 0; // opened ahead of time
      } else {
        openTmp(); // the early open failed or was used up: try now
      }
      fresh = false;
      image_bytes = 0;
      stamp = false;
      stamped = false;
      note_len = 0;
      if (open && comments_ok) {
        note_len = formatShot(note, sizeof note, captureShot(args.adcs));
        stamp = note_len > 0;
      }
    } else if (msg.kind == ImageMsg::Data) {
      if (open && err >= 0) {
        const uint8_t *src = msg.data;
        uint32_t nwrite = msg.len;
        if (stamp) {
          stamp = false;
          const uint32_t n = jpegAttachComment(
              framed, msg.data, msg.len, note, static_cast<uint16_t>(note_len));
          if (n > 0) {
            src = framed;
            nwrite = n;
            stamped = true;
          }
        }
        const lfs_ssize_t wrote =
            lfs_file_write(&flash_fs(), &img.file, src, nwrite);
        if (wrote < 0) {
          err = wrote; // LFS_ERR_NOSPC when full: the image fails, CM4 keeps it
        } else {
          image_bytes += wrote;
        }
      }
    } else { // End
      bool saved = false;
      char name[16] = "";
      if (open) {
        const int close_err = lfs_file_close(&flash_fs(), &img.file);
        open = false;
        if (err >= 0) {
          err = close_err;
        }
        if (msg.ok && err >= 0) {
          nextImageName(name);
          err = lfs_rename(&flash_fs(), kTmpImage, name);
          saved = err >= 0;
        }
        if (!saved) {
          lfs_remove(&flash_fs(), kTmpImage);
        }
      }
      xQueueOverwrite(args.link->saved, &saved);
      last_image_failed = !saved;
      storage_full = err == LFS_ERR_NOSPC;
      if (saved) {
        images_saved.fetch_add(1);
        used_blocks.fetch_add((image_bytes + W25Q128::kSectorSize - 1) /
                              W25Q128::kSectorSize);
        printf("saved %s, %lu bytes%s%s\n", name,
               static_cast<unsigned long>(image_bytes), stamped ? " " : "",
               stamped ? note : "");
      } else {
        printf("image dropped (%s, lfs %d)\n", msg.ok ? "flash" : "transfer",
               err);
      }
      openTmp(); // for the next image, while the CM4 is between images
    }
  }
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

// At most kHexLine bytes. One printf per line, so text from other tasks can't
// land in the middle of it.
constexpr uint32_t kHexLine = 64;
void printHex(const uint8_t *buf, uint32_t n) {
  static const char kDigits[] = "0123456789ABCDEF";
  char line[2 * kHexLine + 1];
  uint32_t len = 0;
  for (uint32_t i = 0; i < n && i < kHexLine; ++i) {
    line[len++] = kDigits[buf[i] >> 4];
    line[len++] = kDigits[buf[i] & 0xF];
  }
  line[len] = '\0';
  printf("%s\n", line);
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
  unsigned files = 0;
  while (lfs_dir_read(&flash_fs(), &dir, &entry) > 0) {
    if (entry.type == LFS_TYPE_REG) {
      printf("%10lu  %s\n", static_cast<unsigned long>(entry.size), entry.name);
      ++files;
    }
  }
  lfs_dir_close(&flash_fs(), &dir);
  printf("%u files\n", files); // tells tools/console.html the list is complete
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

// A dump is BEGIN <name> <size>, hex lines, END <crc>. It is sent one line per
// dumpStep() so the flight console can still act on `s` (stop motors) during it.
bool dumping = false;
uint32_t dump_crc = 0;

void dumpBegin(const char *name) {
  if (dumping) {
    lfs_file_close(&flash_fs(), &file.file);
    dumping = false;
  }
  const int err = flash_file_open(file, name, LFS_O_RDONLY);
  if (err < 0) {
    printf("open failed (%d)\n", err);
    return;
  }
  printf("BEGIN %s %ld\n", name,
         static_cast<long>(lfs_file_size(&flash_fs(), &file.file)));
  dump_crc = kCrcInit;
  dumping = true;
}

// Returns false once there is nothing left to send
bool dumpStep() {
  if (!dumping) {
    return false;
  }
  const lfs_ssize_t n =
      lfs_file_read(&flash_fs(), &file.file, chunk, kHexLine);
  if (n > 0) {
    dump_crc = lfs_crc(dump_crc, chunk, n);
    printHex(chunk, n);
    return true;
  }
  lfs_file_close(&flash_fs(), &file.file);
  dumping = false;
  if (n < 0) {
    printf("ERROR read failed (%ld)\n", static_cast<long>(n));
  } else {
    printf("END %08lX\n", static_cast<unsigned long>(crcDone(dump_crc)));
  }
  return false;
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
    dumpBegin(arg);
    while (dumpStep()) {
    }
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

TaskHandle_t createWriteToFlashTask(W25Q128 *flash, ImageLink *link,
                                    const Adcs *adcs) {
  static WriterArgs args;
  args = {flash, link, adcs};
  TaskHandle_t handle = nullptr;
  // 1024 words: littlefs needs far more than tasks::STACK_SIZE. Same priority
  // as the camera and gimbal tasks: below them it fell behind the CM4 and the
  // 8-chunk queue filled (FAIL (queue full)).
  xTaskCreate(writeToFlashTask, "Write to Flash Task", 1024, &args,
              tasks::DEFAULT_PRIORITY + 2, &handle);
  return handle;
}

bool flash_command(char *line) {
  if (line[0] != 'l' && line[0] != 'd') {
    return false;
  }
  char *name = line + 1;
  while (*name == ' ') {
    ++name;
  }
  if (!mounted) {
    printf("file system not mounted\n");
  } else if (line[0] == 'l') {
    list();
  } else if (*name == '\0') {
    printf("needs a file name\n");
  } else {
    dumpBegin(name);
  }
  return true;
}

bool flash_dump_step() { return dumpStep(); }

FlashStatus flash_status() {
  const uint32_t pct = used_blocks.load() * 100 / kBlocks;
  return {mounted.load(), storage_full.load(), last_image_failed.load(),
          images_saved.load(), static_cast<uint8_t>(pct < 100 ? pct : 100)};
}

TaskHandle_t createFlashConsoleTask(W25Q128 *flash) {
  TaskHandle_t handle = nullptr;
  // 1536 words: printf plus littlefs's own call depth
  xTaskCreate(flashConsoleTask, "Flash Console", 1536, flash,
              tasks::DEFAULT_PRIORITY + 1, &handle);
  return handle;
}
