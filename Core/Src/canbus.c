/*
 * canbus.c
 *
 *  Created on: Nov 24, 2026
 *      Author: Orsted-793
 */

#include "canbus.h"
#include "main.h"
#include <string.h>

extern CAN_HandleTypeDef hcan1;
#define CAN_HANDLE hcan1

uint32_t can_tx_errors = 0;

bool can_start(void)
{
    CAN_FilterTypeDef f = {0};

    f.FilterBank = 0;
    f.FilterMode = CAN_FILTERMODE_IDMASK;
    f.FilterScale = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh = 0;
    f.FilterIdLow = 0;
    f.FilterMaskIdHigh = 0;
    f.FilterMaskIdLow = 0;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation = ENABLE;
    f.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&CAN_HANDLE, &f) != HAL_OK) return false;
    return (HAL_CAN_Start(&CAN_HANDLE) == HAL_OK);
}
void can_send(uint32_t can_id, uint8_t length, const uint8_t *data)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mailbox = 0;
    uint8_t  buf[8] = {0};

    if (length > 8U) length = 8U;
    if (data != NULL && length > 0U) {
        memcpy(buf, data, length);
    }

    hdr.StdId = can_id;
    hdr.ExtId = 0U;
    hdr.IDE = CAN_ID_STD;
    hdr.RTR = CAN_RTR_DATA;
    hdr.DLC = length;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&CAN_HANDLE) == 0U) {
        can_tx_errors++;
        return;
    }

    if (HAL_CAN_AddTxMessage(&CAN_HANDLE, &hdr, buf, &mailbox) != HAL_OK) {
        can_tx_errors++;
    }

    HAL_GPIO_TogglePin(GPIOD, LD3_Pin);
}

bool can_receive(CanRcv_t *result)
{
    CAN_RxHeaderTypeDef hdr;
    uint8_t raw_data[8] = {0};

    if (result == NULL) return false;
    if (HAL_CAN_GetRxFifoFillLevel(&CAN_HANDLE, CAN_RX_FIFO0) == 0U) return false;
    if (HAL_CAN_GetRxMessage(&CAN_HANDLE, CAN_RX_FIFO0, &hdr, raw_data) != HAL_OK) return false;

    if (hdr.RTR != CAN_RTR_DATA) return false;

    result->id  = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
    result->len = (uint8_t)hdr.DLC;
    if (result->len > 8U) result->len = 8U;
    memcpy(result->data, raw_data, result->len);

    HAL_GPIO_TogglePin(GPIOD, LD4_Pin);
    return true;
}

void can_force_recover(void)
{
    HAL_CAN_Stop(&CAN_HANDLE);
    HAL_CAN_Start(&CAN_HANDLE);
}

void can_check_and_recover(void)
{
    uint32_t err = HAL_CAN_GetError(&CAN_HANDLE);
    uint32_t fifo0_level = HAL_CAN_GetRxFifoFillLevel(&CAN_HANDLE, CAN_RX_FIFO0);

    if (err != HAL_CAN_ERROR_NONE || fifo0_level >= 3U) {
        can_force_recover();
    }
}
