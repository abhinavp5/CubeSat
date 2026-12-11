#include "SpaceCan.h"
#include "peripheral_map.h"
#include "pindef.h"
#include <unordered_map>

// Imported CubeMX code, Platform/STM32G474VET3/Src/fdcan.c
extern "C" {
FDCAN_HandleTypeDef *FDCAN_init(FDCAN_GlobalTypeDef *inst, uint32_t baudrate);
void HAL_FDCAN_MspInit_custom(FDCAN_GlobalTypeDef *inst, Pin pin, uint8_t af);
}

// Only validates and claims the pins, like SPI: the FDCAN handles come from
// FDCAN_init() once the clocks are up.
SpaceCan::SpaceCan(Pin nominal_bus_RX, Pin nominal_bus_TX, Pin redundant_bus_RX,
                   Pin redundant_bus_TX, uint8_t node_id)
    : node_id{node_id}, nominal_{nullptr, nominal_bus_RX, nominal_bus_TX},
      redundant_{nullptr, redundant_bus_RX, redundant_bus_TX} {
  initialized = _validate_can_pin();
  // setting up correct TX Packet
  txHeader.Identifier = node_id;
  txHeader.IdType = FDCAN_STANDARD_ID;     // 11-bit CAN ID
  txHeader.TxFrameType = FDCAN_DATA_FRAME; // normal data frame
  txHeader.DataLength = FDCAN_DLC_BYTES_0;
  txHeader.ErrorStateIndicator = FDCAN_ESI_ACTIVE;
  txHeader.BitRateSwitch = FDCAN_BRS_OFF; // no faster data phase
  txHeader.FDFormat = FDCAN_CLASSIC_CAN;  // Classic CAN, NOT CAN-FD
  txHeader.TxEventFifoControl = FDCAN_NO_TX_EVENTS;
  txHeader.MessageMarker = 0;

  lock = xSemaphoreCreateMutex();
  this->rxQueue = xQueueCreate(RX_QUEUE_SIZE, sizeof(CanMsg));
}

// Each bus needs its RX and TX on one FDCAN instance, and the two buses must
// be on different instances. On success claims the pins and both instances.
bool SpaceCan::_validate_can_pin() {
  const Pin pins[] = {nominal_.CAN_Rx, nominal_.Can_tx, redundant_.CAN_Rx,
                      redundant_.Can_tx};
  for (size_t i = 0; i < 4; ++i) {
    if (!pin_is_available(pins[i])) {
      return false;
    }
    for (size_t j = i + 1; j < 4; ++j) {
      if (pins[i].id == pins[j].id) {
        return false;
      }
    }
  }

  int nominal_idx = -1;
  int redundant_idx = -1;
  for (size_t idx = 0; idx < can_peripheral_list.size(); ++idx) {
    const valid_can_configs &p = can_peripheral_list[idx];
    // The imported fdcan.c only generated FDCAN1 and FDCAN2
    if (p.handle() == FDCAN3 || occupied_map_[idx]) {
      continue;
    }
    const int n_rx = find_af(p.RX, nominal_.CAN_Rx);
    const int n_tx = find_af(p.TX, nominal_.Can_tx);
    const int r_rx = find_af(p.RX, redundant_.CAN_Rx);
    const int r_tx = find_af(p.TX, redundant_.Can_tx);
    if (nominal_idx < 0 && n_rx >= 0 && n_tx >= 0) {
      nominal_idx = static_cast<int>(idx);
      nominal_rx_af_ = static_cast<uint8_t>(n_rx);
      nominal_tx_af_ = static_cast<uint8_t>(n_tx);
    } else if (redundant_idx < 0 && r_rx >= 0 && r_tx >= 0) {
      redundant_idx = static_cast<int>(idx);
      redundant_rx_af_ = static_cast<uint8_t>(r_rx);
      redundant_tx_af_ = static_cast<uint8_t>(r_tx);
    }
  }
  if (nominal_idx < 0 || redundant_idx < 0) {
    return false;
  }

  occupied_map_[nominal_idx] = true;
  occupied_map_[redundant_idx] = true;
  for (const Pin &pin : pins) {
    claim_pin(pin);
  }
  nominal_.can_handle = can_peripheral_list[nominal_idx].handle();
  redundant_.can_handle = can_peripheral_list[redundant_idx].handle();
  return true;
}

bool SpaceCan::configureFilters(FDCAN_HandleTypeDef *bus) {
  // Dual Filter 1 Heartbeat and SYnc
  FDCAN_FilterTypeDef filter{};
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 0;
  filter.FilterType = FDCAN_FILTER_DUAL; // match FilterID1 or FilterID2
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = static_cast<uint16_t>(CAN_MSG_ID::HEARTBEAT);
  filter.FilterID2 = static_cast<uint16_t>(CAN_MSG_ID::SYNC);
  if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) {
    return false;
  }

  // Dual Filter 2 SCET Time and UTC Time
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 1;
  filter.FilterType = FDCAN_FILTER_DUAL; // match FilterID1 or FilterID2
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = static_cast<uint16_t>(CAN_MSG_ID::SCET_TIME);
  filter.FilterID2 = static_cast<uint16_t>(CAN_MSG_ID::UTC_TIME);
  if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) {
    return false;
  }
  // Dual Filter 3 Node ID
  filter.IdType = FDCAN_STANDARD_ID;
  filter.FilterIndex = 2;
  filter.FilterType = FDCAN_FILTER_DUAL; // match FilterID1 or FilterID2
  filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  filter.FilterID1 = static_cast<uint16_t>(CAN_MSG_ID::REQUEST) + this->node_id;
  filter.FilterID2 = static_cast<uint16_t>(CAN_MSG_ID::REQUEST) + this->node_id;
  if (HAL_FDCAN_ConfigFilter(bus, &filter) != HAL_OK) {
    return false;
  }
  return HAL_FDCAN_ConfigGlobalFilter(bus, FDCAN_REJECT, FDCAN_REJECT,
                                      FDCAN_REJECT_REMOTE,
                                      FDCAN_REJECT_REMOTE) == HAL_OK;
}

bool SpaceCan::init(uint32_t baudrate) {
  if (!initialized) {
    return false; // invalid pins or FDCAN instances already claimed
  }
  if (current_bus_ != nullptr) {
    return true;
  }
  // The imported fdcan.c picks the prescaler from a 16 MHz FDCAN clock (PCLK1)
  if (HAL_RCC_GetPCLK1Freq() != BAUD_CLOCK_HZ) {
    return false;
  }

  // The imported MspInit only enables the ports of CubeMX's original pins
  auto init_pin = [](FDCAN_GlobalTypeDef *inst, Pin pin, uint8_t af) {
    enable_port_clock(pin.block);
    HAL_FDCAN_MspInit_custom(inst, pin, af);
  };
  init_pin(nominal_.can_handle, nominal_.CAN_Rx, nominal_rx_af_);
  init_pin(nominal_.can_handle, nominal_.Can_tx, nominal_tx_af_);
  init_pin(redundant_.can_handle, redundant_.CAN_Rx, redundant_rx_af_);
  init_pin(redundant_.can_handle, redundant_.Can_tx, redundant_tx_af_);

  // The imported MX_FDCANx_Init swallows HAL errors, so check the handle state
  FDCAN_HandleTypeDef *nominal = FDCAN_init(nominal_.can_handle, baudrate);
  FDCAN_HandleTypeDef *redundant = FDCAN_init(redundant_.can_handle, baudrate);
  if (nominal == nullptr || nominal->State != HAL_FDCAN_STATE_READY ||
      redundant == nullptr || redundant->State != HAL_FDCAN_STATE_READY) {
    return false;
  }
  nominal_hfdcan_bus_ = nominal;
  redundant_hfdcan_bus_ = redundant;
  current_bus_ = nominal;
  instance_ = this;
  return true;
}

SpaceCan *SpaceCan::fromHandle(FDCAN_HandleTypeDef *handle) {
  SpaceCan *bus = instance_;
  if (bus != nullptr && (handle == bus->nominal_hfdcan_bus_ ||
                         handle == bus->redundant_hfdcan_bus_)) {
    return bus;
  }
  return nullptr;
}

uint8_t SpaceCan::start() {
  if (current_bus_ == nullptr) {
    return 1; // init() not run or failed
  }

  if (!configureFilters(current_bus_)) {
    return 1;
  }

  // Start CAN peripheral
  if (HAL_FDCAN_Start(current_bus_) != HAL_OK) {
    return 1;
  }

  // Enable Callback Notifications
  if (HAL_FDCAN_ActivateNotification(
          current_bus_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
    return 1;
  }

  last_heartbeat_ = xTaskGetTickCount(); // full timeout before first failover
  return 0;
}

uint8_t SpaceCan::write(const CanMsg *msg) {
  if (current_bus_ == nullptr) {
    return 1;
  }
  xSemaphoreTake(lock, portMAX_DELAY); // Acquire the lock
  txHeader.Identifier = msg->id;
  txHeader.DataLength = bytesToDlc(msg->len);
  // The hardware holds 3 frames and one reply can be 5. A frame takes ~0.1 ms
  // at 1 Mbit/s, so this only times out if nobody on the bus acknowledges.
  for (int ms = 0; ms < TX_WAIT_MS; ++ms) {
    if (HAL_FDCAN_GetTxFifoFreeLevel(current_bus_) > 0) {
      break;
    }
    vTaskDelay(pdMS_TO_TICKS(1));
  }
  HAL_StatusTypeDef status =
      HAL_FDCAN_AddMessageToTxFifoQ(current_bus_, &txHeader, msg->data);
  xSemaphoreGive(lock);
  if (status != HAL_OK) {
    return 1;
  }
  return 0;
}

bool SpaceCan::switchBus() {
  if (current_bus_ == nullptr) {
    return false;
  }
  // Drop unsent frames, or they'd go out stale when this bus is used again
  HAL_FDCAN_AbortTxRequest(current_bus_, FDCAN_TX_BUFFER0 | FDCAN_TX_BUFFER1 |
                                             FDCAN_TX_BUFFER2);
  // Back to READY, else switching back to this bus later can't set filters
  HAL_FDCAN_Stop(current_bus_);
  if (current_bus_ == nominal_hfdcan_bus_) {
    current_bus_ = redundant_hfdcan_bus_;
  } else {
    current_bus_ = nominal_hfdcan_bus_;
  }
  // Restart the CAN Peripheral
  if (!configureFilters(current_bus_) ||
      HAL_FDCAN_Start(current_bus_) != HAL_OK) {
    return false;
  }

  if (HAL_FDCAN_ActivateNotification(
          current_bus_, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0) != HAL_OK) {
    return false;
  }
  last_heartbeat_ = xTaskGetTickCount(); // give the new bus a full timeout
  return true;
}

uint8_t SpaceCan::read(CanMsg *msg, TickType_t timeout) {
  return initialized && xQueueReceive(this->rxQueue, msg, timeout) == pdTRUE;
}

void SpaceCan::setHousekeeping(const HouseKeepingData &data) {
  housekeeping_ = data;
  if (periodic_hk_) {
    sendHousekeeping();
  }
}

bool SpaceCan::sendPacket(SPACECAN_SERVICE service, const uint8_t *data,
                          size_t len) {
  uint8_t packet[3 + HK_DATA_LEN]; // the housekeeping report is the longest
  if (len > sizeof packet - 2) {
    return false;
  }
  packet[0] = static_cast<uint8_t>(static_cast<uint16_t>(service) >> 8);
  packet[1] = static_cast<uint8_t>(service);
  for (size_t i = 0; i < len; ++i) {
    packet[2 + i] = data[i];
  }
  for (uint8_t n = 0; n < spacecan_frame_count(2 + len); ++n) {
    CanMsg msg{};
    msg.id = static_cast<uint16_t>(CAN_MSG_ID::REPLY) + node_id;
    msg.len = spacecan_frame(packet, 2 + len, n, msg.data);
    if (write(&msg) != 0) {
      return false; // the rest is useless without this frame
    }
  }
  return true;
}

void SpaceCan::sendHousekeeping() {
  HouseKeepingData hk = housekeeping_;
  if (onRedundantBus()) {
    hk.flags |= HK_REDUNDANT_BUS;
  }
  uint8_t encoded[HK_DATA_LEN];
  hk_encode(hk, encoded);
  uint8_t data[1 + HK_DATA_LEN] = {HK_REPORT_ID};
  for (size_t i = 0; i < HK_DATA_LEN; ++i) {
    data[1 + i] = encoded[i];
  }
  sendPacket(SPACECAN_SERVICE::REP_SINGLE_HOUSEKEEPING, data, sizeof data);
}

void SpaceCan::handleMessage(const CanMsg *msg) {
  // HEARTBEAT is handled in handleRxInterrupt(); SYNC and the time messages
  // are not used. Only our own REQUEST carries a service.
  // Request frame: [frames - 1, index, service, subtype, args...]
  if (msg->id != static_cast<uint16_t>(CAN_MSG_ID::REQUEST) + node_id ||
      msg->len < SPACECAN_HEADER_LEN + 2 || msg->data[1] != 0) {
    return;
  }
  const uint8_t *request = &msg->data[SPACECAN_HEADER_LEN]; // service, subtype
  const uint8_t *args = request + 2;
  const size_t arg_count = msg->len - SPACECAN_HEADER_LEN - 2;
  // single-frame requests only (up to 4 argument bytes), which covers
  // Table 7. Reassemble frames if a longer request is ever added.
  const bool single_frame = msg->data[0] == 0;
  // Housekeeping requests list report ids: [count, id...]. We have one report.
  const bool our_report =
      arg_count == 2 && args[0] == 1 && args[1] == HK_REPORT_ID;

  const auto service =
      static_cast<SPACECAN_SERVICE>(request[0] << 8 | request[1]);
  bool accepted = false;
  switch (service) {
  case SPACECAN_SERVICE::ENABLE_PERIODIC_HOUSEKEEPING:
  case SPACECAN_SERVICE::DISABLE_PERIODIC_HOUSEKEEPING:
  case SPACECAN_SERVICE::REQUEST_SINGLE_HOUSEKEEPING:
    accepted = single_frame && our_report;
    break;
  case SPACECAN_SERVICE::CONNECTION_TEST:
    accepted = single_frame;
    break;
  case SPACECAN_SERVICE::PERFORM_FUNCTION:
    // TODO: PREP_PCB_POWER_OFF and SAFE_SPACECRAFT (function ID in args[0])
  case SPACECAN_SERVICE::REQUEST_PARAMETER_REPORT:
    // TODO: reply REP_PARAMETER_REPORT with the parameters
  default:
    break;
  }
  if (!accepted) {
    sendPacket(SPACECAN_SERVICE::REP_REJECTED, request, 2);
    return;
  }

  // Same order as LibreCube's responder: accepted, result, done
  sendPacket(SPACECAN_SERVICE::REP_ACCEPTED, request, 2);
  if (service == SPACECAN_SERVICE::ENABLE_PERIODIC_HOUSEKEEPING) {
    periodic_hk_ = true;
  } else if (service == SPACECAN_SERVICE::DISABLE_PERIODIC_HOUSEKEEPING) {
    periodic_hk_ = false;
  } else if (service == SPACECAN_SERVICE::REQUEST_SINGLE_HOUSEKEEPING) {
    sendHousekeeping();
  } else {
    sendPacket(SPACECAN_SERVICE::REP_CONNECTION_TEST, nullptr, 0);
  }
  sendPacket(SPACECAN_SERVICE::REP_SUCCESS, request, 2);
}

void SpaceCan::handleRxInterrupt() {
  FDCAN_RxHeaderTypeDef header{};
  CanMsg msg{};

  if (HAL_FDCAN_GetRxMessage(current_bus_, FDCAN_RX_FIFO0, &header, msg.data) !=
      HAL_OK) {
    return;
  }
  msg.id = static_cast<uint16_t>(header.Identifier);
  msg.len = dlcToBytes(header.DataLength);
  if (msg.id == static_cast<uint16_t>(CAN_MSG_ID::HEARTBEAT)) {
    last_heartbeat_ = xTaskGetTickCountFromISR();
  }
  // Check the type of message and handle accordingly

  BaseType_t xHigherPriorityTaskWoken = pdFALSE;
  xQueueSendFromISR(rxQueue, &msg, &xHigherPriorityTaskWoken);
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

uint32_t SpaceCan::bytesToDlc(uint8_t len) const {
  if (len > 8) {
    len = 8;
  }

  switch (len) {
  case 0:
    return FDCAN_DLC_BYTES_0;
  case 1:
    return FDCAN_DLC_BYTES_1;
  case 2:
    return FDCAN_DLC_BYTES_2;
  case 3:
    return FDCAN_DLC_BYTES_3;
  case 4:
    return FDCAN_DLC_BYTES_4;
  case 5:
    return FDCAN_DLC_BYTES_5;
  case 6:
    return FDCAN_DLC_BYTES_6;
  case 7:
    return FDCAN_DLC_BYTES_7;
  case 8:
    return FDCAN_DLC_BYTES_8;
  default:
    return FDCAN_DLC_BYTES_8;
  }
}

uint8_t SpaceCan::dlcToBytes(uint32_t dlc) const {
  switch (dlc) {
  case FDCAN_DLC_BYTES_0:
    return 0;
  case FDCAN_DLC_BYTES_1:
    return 1;
  case FDCAN_DLC_BYTES_2:
    return 2;
  case FDCAN_DLC_BYTES_3:
    return 3;
  case FDCAN_DLC_BYTES_4:
    return 4;
  case FDCAN_DLC_BYTES_5:
    return 5;
  case FDCAN_DLC_BYTES_6:
    return 6;
  case FDCAN_DLC_BYTES_7:
    return 7;
  case FDCAN_DLC_BYTES_8:
    return 8;
  default:
    return 8; // conservative fallback
  }
}

extern "C" {
/*
CAN Interupt
*/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan,
                               uint32_t RxFifo0ITs) {
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0) {
    return;
  }
  if (SpaceCan *bus = SpaceCan::fromHandle(hfdcan)) {
    bus->handleRxInterrupt();
  }
}
}
