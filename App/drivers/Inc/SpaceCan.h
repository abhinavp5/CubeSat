#ifndef SPACE_CAN_H
#define SPACE_CAN_H

#include <cstdint>

#include "FreeRTOS.h"
#include "queue.h"
#include "semphr.h"
#include "stm32g4xx_hal.h"

#include "SpaceConfig.h"

struct CanMsg
{
    uint16_t id; // 11 bit identifier
    uint8_t len; // num of bytes in the payload
    uint8_t data[8];
};

class SpaceCan
{
public:
    SpaceCan(FDCAN_HandleTypeDef *hfdcan,
             uint8_t node_id = static_cast<uint8_t>(CAN_ID_TYPE::PAYLOAD1));

    uint8_t start();
    uint8_t write(const CanMsg *msg);
    uint8_t read(CanMsg *msg, TickType_t timeout = portMAX_DELAY);
    static SpaceCan *fromHandle(FDCAN_HandleTypeDef *handle);
    void handleRxInterrupt();

private:
    static constexpr UBaseType_t RX_QUEUE_SIZE = 16;
    static SpaceCan *instances[2];
    uint8_t node_id;
    FDCAN_HandleTypeDef *hfdcan;
    FDCAN_TxHeaderTypeDef txHeader;
    SemaphoreHandle_t lock;
    bool initialized;
    QueueHandle_t rxQueue;
    uint32_t bytesToDlc(uint8_t len) const;
    uint8_t dlcToBytes(uint32_t dlc) const;
};
#endif /* SPACE_CAN_H */
