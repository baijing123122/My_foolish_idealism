#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "main.h"
#include "fdcan.h"




uint8_t FDCAN_Init(FDCAN_HandleTypeDef *hfdcan, uint32_t fifo);
uint8_t FDCAN_CLASSIC_TxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t len, uint8_t *data);
uint8_t FDCAN_BRS_TxMessage(FDCAN_HandleTypeDef *hfdcan, uint32_t id, uint8_t len, uint8_t *data);

#endif
