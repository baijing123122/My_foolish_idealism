#ifndef __BSP_USART_H
#define __BSP_USART_H

#include "main.h"

void DMA_Double_Buffering_Init(uint8_t *rx1_buf,
                               uint8_t *rx2_buf,
                               uint16_t dma_buf_num,
                               UART_HandleTypeDef *huart,
                               DMA_HandleTypeDef *hdma_usart_rx);

void RC_Unable(UART_HandleTypeDef *huart);

void RC_Restart(uint16_t dma_buf_num , UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_rx);

#endif
