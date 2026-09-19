#include "SpaceCan.h"
#include "SpaceConfig.h"

SpaceCan *SpaceCan::instances[2] = {nullptr, nullptr};

SpaceCan::SpaceCan(FDCAN_HandleTypeDef *hfdcan, uint8_t node_id)
{
    this->node_id = node_id;
    this->hfdcan = hfdcan;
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
    instances[hfdcan->Instance == FDCAN1 ? 0 : 1] = this;
    lock = xSemaphoreCreateMutex();
    this->rxQueue = xQueueCreate(RX_QUEUE_SIZE, sizeof(CanMsg)) :
}

SpaceCan *SpaceCan::fromHandle(FDCAN_HandleTypeDef *handle)
{
    return instances[handle->Instance == FDCAN1 ? 0 : 1];
}

uint8_t SpaceCan::start()
{
    if (!initialized)
    {
        return 1;
    }

    // Setup the filter to only accept to current address (0x05 for Sci Board)
    FDCAN_FilterTypeDef filter{};
    filter.IdType = FDCAN_STANDARD_ID;
    filter.FilterIndex = 0;
    filter.FilterType = FDCAN_FILTER_MASK;
    filter.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
    filter.FilterID1 = node_id; // ID to match
    filter.FilterID2 = 0x7FF;   // compare all 11 ID bits

    if (HAL_FDCAN_ConfigFilter(hfdcan, &filter) != HAL_OK)
    {
        return 1;
    }

    // Global Filter
    if (HAL_FDCAN_ConfigGlobalFilter(
            hfdcan,
            FDCAN_REJECT,
            FDCAN_REJECT,
            FDCAN_REJECT_REMOTE,
            FDCAN_REJECT_REMOTE) != HAL_OK)
    {
        return 1;
    }

    // Start CAN peripheral
    if (HAL_FDCAN_Start(hfdcan) != HAL_OK)
    {
        return 1;
    }

    // Enable Callback Notifications
    if (HAL_FDCAN_ActivateNotification(
            hfdcan,
            FDCAN_IT_RX_FIFO0_NEW_MESSAGE,
            0) != HAL_OK)
    {
        return 1;
    }

    return 0;
}

uint8_t SpaceCan::write(const CanMsg *msg)
{
    if (!initialized)
    {
        return 1;
    }
    xSemaphoreTake(lock, portMAX_DELAY); // Acquire the lock
    txHeader.Identifier = msg->id;
    txHeader.DataLength = bytesToDlc(msg->len);
    HAL_StatusTypeDef status =
        HAL_FDCAN_AddMessageToTxFifoQ(
            hfdcan,
            &txHeader,
            msg->data);
    xSemaphoreGive(lock);
    if (status != HAL_OK)
    {
        return 1;
    }
    return 0;
}

uint8_t SpaceCan::read(CanMsg *msg, TickType_t timeout)
{
    if (!initialized)
    {
        return 1;
    }
    return xQueueReceive(this->rxQueue, msg, timeout);
}

void SpaceCan::handleRxInterrupt()
{
    FDCAN_RxHeaderTypeDef header{};
    CanMsg msg{};

    if (HAL_FDCAN_GetRxMessage(
            hfdcan,
            FDCAN_RX_FIFO0,
            &header,
            msg.data) != HAL_OK)
    {
        return;
    }
    BaseType_t xHigherPriorityTaskWoken = pdFALSE;
    xQueueSendFromISR(rxQueue, &msg, &xHigherPriorityTaskWoken);
    portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}

uint32_t SpaceCan::bytesToDlc(uint8_t len) const
{
    // Clamp to 8 bytes; extend if you move to CAN FD later.
    if (len > 8)
    {
        len = 8;
    }

    switch (len)
    {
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

uint8_t SpaceCan::dlcToBytes(uint32_t dlc) const
{
    switch (dlc)
    {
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

extern "C"
{
    /*
    CAN Interupt
    */
    void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
    {
        if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0)
        {
            return;
        }
        if (SpaceCan *bus = SpaceCan::fromHandle(hfdcan))
        {
            bus->handleRxInterrupt();
        }
    }
}
