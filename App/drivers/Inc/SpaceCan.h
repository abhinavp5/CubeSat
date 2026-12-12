#ifndef SPACE_CAN_H
#define SPACE_CAN_H

#include <bitset>
#include <cstdint>

#include "FreeRTOS.h"
#include "peripheral_map.h"
#include "pindef.h"
#include "queue.h"
#include "semphr.h"
#include "stm32g4xx_hal.h"

#include "SpaceCanConfig.h"

struct CanMsg {
  uint16_t id; // 11 bit identifier
  uint8_t len; // num of bytes in the payload
  uint8_t data[8];
};

class SpaceCan {
public:
  SpaceCan(Pin nominal_bus_RX, Pin nominal_bus_TX, Pin redundant_bus_RX,
           Pin redundant_bus_TX,
           uint8_t node_id = static_cast<uint8_t>(CAN_ID_TYPE::PENTACUBE));

  // FDCAN clock the imported fdcan.c assumes (HSI, no APB1 divider)
  static constexpr uint32_t BAUD_CLOCK_HZ = 16000000;

  // Configures the pins and both FDCAN instances. Call once after
  // SystemClock_Config(), before start().
  bool init(uint32_t baudrate = 1000000);
  uint8_t start();
  uint8_t write(const CanMsg *msg);
  bool switchBus();
  uint8_t read(CanMsg *msg, TickType_t timeout = portMAX_DELAY);
  void handleMessage(const CanMsg *msg); // call from a task after read()
  static SpaceCan *fromHandle(FDCAN_HandleTypeDef *handle);
  void handleRxInterrupt();

  static constexpr uint16_t HEARTBEAT_INTERVAL_MS = 500; // OBC sends one per
  static constexpr uint8_t MAX_MISSED_HEARTBEATS = 10;   // then switchBus()
  // Whole heartbeat intervals since the last one arrived on the current bus
  uint32_t get_missed_heartbeat() const {
    return (xTaskGetTickCount() - last_heartbeat_) /
           pdMS_TO_TICKS(HEARTBEAT_INTERVAL_MS);
  }

  bool onRedundantBus() const {
    return current_bus_ != nullptr && current_bus_ == redundant_hfdcan_bus_;
  }
  void setHousekeeping(const HouseKeepingData &data);
  void requestSingleHousekeeping();
  void performFunction(SPACECAN_FUNCTION function);
  void requestConnectionTest();
  void requestParameterReport();

private:
  static constexpr uint8_t RX_QUEUE_SIZE = 16;
  static constexpr int TX_WAIT_MS = 10;
  uint8_t node_id;
  // Instance + pins of each bus; can_handle is filled by _validate_can_pin()
  can_peripheral nominal_{};
  can_peripheral redundant_{};
  bool periodic_hk_ = false;
  // Until the first sample arrives, report that nothing has been measured
  HouseKeepingData housekeeping_{
      0, 0, 0, 0, 0, 0, 0, HK_INA226_FAIL | HK_NO_ADCS | HK_NO_FLASH};

  bool sendPacket(SPACECAN_SERVICE service, const uint8_t *data, size_t len);
  void sendHousekeeping();

  // One SpaceCan owns both FDCAN instances fdcan.c supports, so the RX
  // callback only ever needs this one
  inline static SpaceCan *instance_ = nullptr;

  // Written by the RX interrupt, read by the controller task
  volatile TickType_t last_heartbeat_ = 0;

  uint8_t nominal_rx_af_ = 0;
  uint8_t nominal_tx_af_ = 0;
  uint8_t redundant_rx_af_ = 0;
  uint8_t redundant_tx_af_ = 0;
  inline static std::bitset<CAN_INSTANCE_LEN> occupied_map_;

  FDCAN_HandleTypeDef *nominal_hfdcan_bus_ = nullptr;
  FDCAN_HandleTypeDef *redundant_hfdcan_bus_ = nullptr;
  FDCAN_HandleTypeDef *current_bus_ = nullptr;

  FDCAN_TxHeaderTypeDef txHeader;
  SemaphoreHandle_t lock;
  bool initialized = false; // pins valid and both FDCAN instances claimed
  QueueHandle_t rxQueue;
  uint32_t bytesToDlc(uint8_t len) const;
  uint8_t dlcToBytes(uint32_t dlc) const;
  bool _validate_can_pin();
  bool configureFilters(FDCAN_HandleTypeDef *bus);
};
#endif /* SPACE_CAN_H */
