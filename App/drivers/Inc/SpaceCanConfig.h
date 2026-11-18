#ifndef SPACE_CAN_CONFIG_H
#define SPACE_CAN_CONFIG_H

#include "FreeRTOS.h"
#include "queue.h"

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
  REQUEST = 0x285    // Originator : OBC
  // REPLY  = 0x300 + NODE_ID Originator Responder board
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

#endif /* SPACE_CAN_CONFIG_H */
