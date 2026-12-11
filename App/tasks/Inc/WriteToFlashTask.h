#ifndef WRITE_TO_FLASH_TASK_H
#define WRITE_TO_FLASH_TASK_H

#include "FreeRTOS.h"
#include "ImageLink.h"
#include "flash.h"
#include "task.h"

class Adcs;

// Inits `flash`, mounts littlefs and saves each image from `link` (see
// image_link()) as imgNNNN.jpg. A JPEG also gets a COM comment taken at the
// start of the transfer: gimbal angle, and the ADCS attitude when `adcs` is
// set. Don't also run the test 10 console: both would mount. `flash` must
// outlive the task. Returns the handle, or nullptr.
TaskHandle_t createWriteToFlashTask(W25Q128 *flash, ImageLink *link,
                                    const Adcs *adcs = nullptr);

struct FlashStatus {
  bool mounted;
  bool full;              // the last image didn't fit
  bool last_image_failed; // transfer or flash error
  uint16_t images_saved;  // since boot
  uint8_t used_pct;       // 0-100
};
FlashStatus flash_status(); // for housekeeping; safe from any task

// Read-only file commands for the flight console: `l` lists files, `d <name>`
// starts a hex dump (tools/console.html reads both). Returns false if `line` is
// something else. After a `d`, call flash_dump_step() until it returns false.
// Both from one task only, and not alongside the test 10 console.
bool flash_command(char *line);
bool flash_dump_step();

// Test 10: inits `flash`, mounts littlefs on it and runs a serial console to
// list, write, dump and delete files and to wipe the chip. `flash` must
// outlive the task. Type h for the commands.
TaskHandle_t createFlashConsoleTask(W25Q128 *flash);

#endif /* WRITE_TO_FLASH_TASK_H */
