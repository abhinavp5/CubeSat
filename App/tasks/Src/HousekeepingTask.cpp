#include "HousekeepingTask.h"
#include "GimbalControlTask.h"
#include "HousekeepingPacket.h"
#include "TaskCommon.h"
#include "WriteToFlashTask.h"
#include "board_pins.h"
#include "ina226.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// Set by vApplicationStackOverflowHook (Core/Src/app_freertos.c)
extern "C" const char *volatile g_stack_overflow_task;

namespace {
// 0.02 ohm shunt: 81.92 mV full scale caps the range at 4.096 A (test 9)
constexpr float kShuntOhms = 0.02f;
constexpr float kMaxAmps = 4.0f;
// TODO: placeholder, no limit is specified anywhere. Only sets a flag.
constexpr int kOvercurrentMa = 3000;

constexpr uint32_t kPrintEvery = 5;     // samples (seconds)
constexpr uint32_t kInaRetryEvery = 10; // samples; each failure prints why

struct HousekeepingArgs {
  const Adcs *adcs;
  QueueHandle_t queue;
  Ina226 *ina;
};

// tenths of a degree, so the line needs no %f (nano.specs has none)
void deg10(int tenths, const char **sign, int *whole, int *frac) {
  const int a = abs(tenths);
  *sign = tenths < 0 ? "-" : "";
  *whole = a / 10;
  *frac = a % 10;
}

void print(const HouseKeepingData &hk, const GimbalStatus &g,
           const Adcs &adcs) {
  static const char *const kGimbal[] = {"OFF", "RUN", "PAUSED", "FAULT"};
  const char *sx, *sy;
  int xw, xf, yw, yf;
  deg10(hk.gimbal_ddeg, &sx, &xw, &xf);
  deg10(static_cast<int>(lroundf(g.angle_y_deg * 10.0f)), &sy, &yw, &yf);
  // One short line per reading. tools/console.html gives each tag its own pane.
  printf("[SYS] up %lu s  heap %u  low %u  flags %02X\n",
         static_cast<unsigned long>(hk.uptime_s),
         static_cast<unsigned>(xPortGetFreeHeapSize()),
         static_cast<unsigned>(xPortGetMinimumEverFreeHeapSize()), hk.flags);
  printf("[PWR] %u mV  %d mA\n", hk.bus_mv, hk.current_ma);
  if (g.reason != nullptr && g.reason[0] != '\0') {
    printf("[GIM] %s %s%d.%d deg %s\n", kGimbal[hk.gimbal_state & 3], sx, xw,
           xf, g.reason);
  } else {
    printf("[GIM] %s %s%d.%d deg\n", kGimbal[hk.gimbal_state & 3], sx, xw, xf);
  }
  printf("[ENC] X %s%d.%d  Y %s%d.%d deg\n", sx, xw, xf, sy, yw, yf);
  printf("[ADCS] ok %lu  bad %lu (stale %lu, spi %lu)\n",
         static_cast<unsigned long>(adcs.ok),
         static_cast<unsigned long>(adcs.bad),
         static_cast<unsigned long>(adcs.stale),
         static_cast<unsigned long>(adcs.spi_fail));
  printf("[FLA] images %u  flash %u%%\n", hk.images_saved, hk.storage_used_pct);
  if (g_stack_overflow_task != nullptr) {
    printf("STACK OVERFLOW in task \"%s\"\n", g_stack_overflow_task);
  }
}

void housekeepingTask(void *arg) {
  const HousekeepingArgs &args = *static_cast<HousekeepingArgs *>(arg);
  bool ina_up = false;
  uint32_t last_adcs_ok = 0;
  TickType_t last_wake = xTaskGetTickCount();

  for (uint32_t n = 0;; ++n) {
    HouseKeepingData hk{};
    hk.uptime_s = xTaskGetTickCount() / configTICK_RATE_HZ;

    if (!ina_up && n % kInaRetryEvery == 0) {
      ina_up = args.ina->init(kShuntOhms, kMaxAmps);
    }
    Ina226Sample power;
    if (ina_up && args.ina->read(power)) {
      hk.bus_mv = static_cast<uint16_t>(lroundf(power.bus_v * 1000.0f));
      hk.current_ma = static_cast<int16_t>(lroundf(power.current_a * 1000.0f));
      if (abs(hk.current_ma) > kOvercurrentMa) {
        hk.flags |= HK_OVERCURRENT;
      }
    } else {
      hk.flags |= HK_INA226_FAIL;
    }

    const GimbalStatus gimbal = gimbal_status();
    hk.gimbal_ddeg = static_cast<int16_t>(lroundf(gimbal.angle_deg * 10.0f));
    hk.gimbal_state = gimbal.state;
    if (gimbal.state == 3) {
      hk.flags |= HK_GIMBAL_FAULT;
    }

    const uint32_t adcs_ok = args.adcs->ok;
    if (adcs_ok == last_adcs_ok) {
      hk.flags |= HK_NO_ADCS;
    }
    last_adcs_ok = adcs_ok;

    const FlashStatus flash = flash_status();
    hk.images_saved = flash.images_saved;
    hk.storage_used_pct = flash.used_pct;
    if (!flash.mounted) {
      hk.flags |= HK_NO_FLASH;
    }
    if (flash.full) {
      hk.flags |= HK_STORAGE_FULL;
    }
    if (flash.last_image_failed) {
      hk.flags |= HK_IMAGE_FAILED;
    }

    xQueueOverwrite(args.queue, &hk);
    if (n % kPrintEvery == 0) {
      print(hk, gimbal, *args.adcs);
    }
    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000));
  }
}
} // namespace

TaskHandle_t createHousekeepingTask(const Adcs *adcs, QueueHandle_t hk_queue) {
  if (hk_queue == nullptr) {
    return nullptr;
  }
  // 0x45. Same I2C3 also has U1 (motor 1, 0x40) and U10 (motor 2, 0x44).
  static Ina226 ina{INA226_SDA, INA226_SCL, 0x45};
  static HousekeepingArgs args;
  args = {adcs, hk_queue, &ina};
  TaskHandle_t handle = nullptr;
  // 768 words: calls printf
  xTaskCreate(housekeepingTask, "Housekeeping", 768, &args,
              tasks::DEFAULT_PRIORITY, &handle);
  return handle;
}
