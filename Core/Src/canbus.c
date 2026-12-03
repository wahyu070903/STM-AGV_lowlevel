/*
 * canbus.c
 *
 *  Created on: Nov 24, 2026
 *      Author: Orsted-793
 */

#include "canbus.h"
#include "main.h"
#include <string.h>

/* Handle dibuat CubeMX (CAN1). Ganti di sini bila pakai CAN2. */
extern CAN_HandleTypeDef hcan1;
#define CAN_HANDLE hcan1

uint32_t can_tx_errors = 0;

bool can_start(void)
{
    CAN_FilterTypeDef f = {0};

    /* Terima semua ID ke FIFO0 (penyaringan ID dilakukan di app) */
    f.FilterBank           = 0;
    f.FilterMode           = CAN_FILTERMODE_IDMASK;
    f.FilterScale          = CAN_FILTERSCALE_32BIT;
    f.FilterIdHigh         = 0;
    f.FilterIdLow          = 0;
    f.FilterMaskIdHigh     = 0;
    f.FilterMaskIdLow      = 0;
    f.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    f.FilterActivation     = ENABLE;
    f.SlaveStartFilterBank = 14;

    if (HAL_CAN_ConfigFilter(&CAN_HANDLE, &f) != HAL_OK) return false;
    return (HAL_CAN_Start(&CAN_HANDLE) == HAL_OK);
}

void can_send(uint32_t can_id, uint8_t length, const uint8_t *data)
{
    CAN_TxHeaderTypeDef hdr;
    uint32_t mailbox;
    uint8_t  buf[8] = {0};

    if (length > 8) length = 8;
    memcpy(buf, data, length);

    hdr.StdId              = can_id;
    hdr.ExtId              = 0;
    hdr.IDE                = CAN_ID_STD;
    hdr.RTR                = CAN_RTR_DATA;
    hdr.DLC                = length;
    hdr.TransmitGlobalTime = DISABLE;

    if (HAL_CAN_GetTxMailboxesFreeLevel(&CAN_HANDLE) == 0 ||
        HAL_CAN_AddTxMessage(&CAN_HANDLE, &hdr, buf, &mailbox) != HAL_OK) {
        can_tx_errors++;
    }
}

bool can_receive(CanRcv_t *result)
{
    CAN_RxHeaderTypeDef hdr;

    if (HAL_CAN_GetRxFifoFillLevel(&CAN_HANDLE, CAN_RX_FIFO0) == 0) return false;
    if (HAL_CAN_GetRxMessage(&CAN_HANDLE, CAN_RX_FIFO0, &hdr, result->data) != HAL_OK) return false;
    if (hdr.RTR != CAN_RTR_DATA) return false;

    result->id  = (hdr.IDE == CAN_ID_STD) ? hdr.StdId : hdr.ExtId;
    result->len = (uint8_t)hdr.DLC;
    return true;
}
