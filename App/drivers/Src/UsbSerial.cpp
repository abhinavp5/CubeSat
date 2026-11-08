#include "UsbSerial.h"

#include "TaskCommon.h"
#include "stm32g4xx_hal.h"
#include "task.h"
#include "tusb.h"

#include <cstring>

namespace {
constexpr TickType_t kWriteTimeout = pdMS_TO_TICKS(50);
QueueHandle_t rx_q = nullptr;

void usbTask(void *) {
  for (;;) {
    tud_task(); // blocks until there is USB work
  }
}

// ---- Descriptors: one CDC port (two interfaces), no serial number ----
constexpr uint16_t kVid = 0xCAFE; // ponytail: TinyUSB's test VID, get a real one before shipping
constexpr uint16_t kPid = 0x4001;

const tusb_desc_device_t kDevice = {
    sizeof(tusb_desc_device_t), // bLength
    TUSB_DESC_DEVICE,
    0x0200, // USB 2.0
    TUSB_CLASS_MISC, MISC_SUBCLASS_COMMON, MISC_PROTOCOL_IAD, // CDC uses an IAD
    CFG_TUD_ENDPOINT0_SIZE,
    kVid,
    kPid,
    0x0100, // bcdDevice
    1,      // iManufacturer
    2,      // iProduct
    0,      // iSerialNumber
    1,      // bNumConfigurations
};

enum { ITF_CDC = 0, ITF_CDC_DATA, ITF_TOTAL };
constexpr uint8_t kEpNotif = 0x81;
constexpr uint8_t kEpOut = 0x02;
constexpr uint8_t kEpIn = 0x82;
constexpr uint16_t kConfigLen = TUD_CONFIG_DESC_LEN + TUD_CDC_DESC_LEN;

const uint8_t kConfig[] = {
    TUD_CONFIG_DESCRIPTOR(1, ITF_TOTAL, 0, kConfigLen, 0x00, 100),
    TUD_CDC_DESCRIPTOR(ITF_CDC, 3, kEpNotif, 8, kEpOut, kEpIn, 64),
};

const char *const kStrings[] = {nullptr, "CubeSat", "CubeSat Science", "Debug"};
uint16_t str_buf[32 + 1];
} // namespace

extern "C" {
uint8_t const *tud_descriptor_device_cb(void) {
  return reinterpret_cast<uint8_t const *>(&kDevice);
}

uint8_t const *tud_descriptor_configuration_cb(uint8_t) { return kConfig; }

uint16_t const *tud_descriptor_string_cb(uint8_t index, uint16_t) {
  size_t n;
  if (index == 0) {
    str_buf[1] = 0x0409; // English
    n = 1;
  } else if (index < sizeof kStrings / sizeof kStrings[0]) {
    const char *s = kStrings[index];
    n = strlen(s);
    if (n > 32) {
      n = 32;
    }
    for (size_t i = 0; i < n; ++i) {
      str_buf[1 + i] = static_cast<uint8_t>(s[i]);
    }
  } else {
    return nullptr;
  }
  str_buf[0] = static_cast<uint16_t>((TUSB_DESC_STRING << 8) | (2 * n + 2));
  return str_buf;
}

// Runs in usbTask, not an interrupt
void tud_cdc_rx_cb(uint8_t) {
  char buf[64];
  uint32_t n;
  while ((n = tud_cdc_read(buf, sizeof buf)) > 0) {
    for (uint32_t i = 0; i < n; ++i) {
      xQueueSend(rx_q, &buf[i], 0); // dropped if the console is behind
    }
  }
}

void USB_HP_IRQHandler(void) { tud_int_handler(0); }
void USB_LP_IRQHandler(void) { tud_int_handler(0); }
void USBWakeUp_IRQHandler(void) { tud_int_handler(0); }
} // extern "C"

bool usb_serial_init(QueueHandle_t rx_queue) {
  rx_q = rx_queue;

  // HSI48 alone is not accurate enough for USB; CRS trims it against the
  // host's 1 kHz start-of-frame.
  __HAL_RCC_CRS_CLK_ENABLE();
  RCC_CRSInitTypeDef crs{};
  crs.Prescaler = RCC_CRS_SYNC_DIV1;
  crs.Source = RCC_CRS_SYNC_SOURCE_USB;
  crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
  crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000U, 1000U);
  crs.ErrorLimitValue = RCC_CRS_ERRORLIMIT_DEFAULT;
  crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;
  HAL_RCCEx_CRSConfig(&crs);

  // Must not be more urgent than FreeRTOS allows for FromISR calls
  HAL_NVIC_SetPriority(USB_HP_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
  HAL_NVIC_SetPriority(USB_LP_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);
  HAL_NVIC_SetPriority(USBWakeUp_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY, 0);

  if (!tud_init(0)) { // also enables the USB interrupts
    return false;
  }
  return xTaskCreate(usbTask, "USB", 512, nullptr, tasks::DEFAULT_PRIORITY + 3,
                     nullptr) == pdPASS;
}

void usb_serial_write(const char *buf, int len) {
  const TickType_t start = xTaskGetTickCount();
  while (len > 0 && tud_cdc_connected()) {
    const uint32_t n = tud_cdc_write(buf, static_cast<uint32_t>(len));
    buf += n;
    len -= static_cast<int>(n);
    if (len > 0) {
      tud_cdc_write_flush();
      if (xTaskGetTickCount() - start > kWriteTimeout) {
        return;
      }
      vTaskDelay(1);
    }
  }
  tud_cdc_write_flush();
}

bool usb_serial_wait_connected(TickType_t timeout) {
  const TickType_t start = xTaskGetTickCount();
  while (!tud_cdc_connected()) {
    if (xTaskGetTickCount() - start >= timeout) {
      return false;
    }
    vTaskDelay(pdMS_TO_TICKS(10));
  }
  return true;
}
