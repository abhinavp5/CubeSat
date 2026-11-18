#ifndef SPACE_CAN_CONFIG_H
#define SPACE_CAN_CONFIG_H

#include "FreeRTOS.h"
#include "queue.h"
#include <cstdint>

struct HouseKeepingData {
  uint16_t bus_mv;    // INA226 VBUS, little-endian on the wire
  int16_t current_ma; // INA226 shunt current, signed
  uint8_t mode;       // HAB_OPERATIONAL_MODE
  uint8_t flags;
};

// Housekeeping flags
constexpr uint8_t HK_REDUNDANT_BUS = 1u << 0;
constexpr uint8_t HK_OVERCURRENT = 1u << 1;
constexpr uint8_t HK_STORAGE_FULL = 1u << 2;
constexpr uint8_t HK_GIMBAL_SLIP = 1u << 3;
constexpr uint8_t HK_INA226_FAIL = 1u << 4;

enum class CAN_ID_TYPE {
  OBC = 0x01,
  ADCS = 0x02,
  COMM = 0x03,
  EPS = 0x04,
  PENTACUBE = 0x05,
  SDR = 0x06
};

enum class CAN_MSG_ID : uint16_t {
  HEARTBEAT = 0x700, // Originator: OBC
  SYNC = 0x80,       // Originator: OBC
  SCET_TIME = 0x180, // Originator: OBC
  UTC_TIME = 0x200,  // Originator: OBC
  REQUEST = 0x280,   // + Node_ID Originator : OBC
  REPLY = 0x300      // + NODE_ID Originator Responder board
};

// HAB Requirements Appendix A, Table 4
enum class HAB_OPERATIONAL_MODE {
  INHIBITED,        // Pentacube OFF
  SAFE,             // Pentacube OFF, initial mode after power-up
  STANDBY,          // Pentacube OFF
  STANDBY_NO_COMMS, // Pentacube OFF
  FLIGHT,           // Pentacube NOMINAL
  FLIGHT_NO_COMMS,  // Pentacube NOMINAL
  BLOCKED,          // Pentacube OFF, storage full
  RF_TEST           // radios only, Pentacube state not specified
};

// Table 7 services: value = service << 8 | subtype, the first two payload
// bytes of a REQUEST/REPLY, so switch on (data[0] << 8 | data[1])
enum class SPACECAN_SERVICE : uint16_t {
  ENABLE_PERIODIC_HOUSEKEEPING = 0x0305,  // 3,5
  DISABLE_PERIODIC_HOUSEKEEPING = 0x0306, // 3,6
  REQUEST_SINGLE_HOUSEKEEPING = 0x031B,   // 3,27
  PERFORM_FUNCTION = 0x0801,              // 8,1, function ID in data[2]
  CONNECTION_TEST = 0x1101,               // 17,1
  REQUEST_PARAMETER_REPORT = 0x1401,      // 20,1
  // Replies
  REP_SUCCESS = 0x0107,             // 1,7
  REP_SINGLE_HOUSEKEEPING = 0x0319, // 3,25
  REP_CONNECTION_TEST = 0x1102,     // 17,2
  REP_PARAMETER_REPORT = 0x1402     // 20,2
};

// Table 8 function IDs for PERFORM_FUNCTION
enum class SPACECAN_FUNCTION : uint8_t {
  POWER_CYCLE_PCB = 0x01, // EPS only
  POWER_ON_PCB = 0x02,    // EPS only
  POWER_OFF_PCB = 0x03,   // EPS only
  PREP_PCB_POWER_OFF = 0x04,
  SAFE_SPACECRAFT = 0xFF
};
#endif /* SPACE_CAN_CONFIG_H */
