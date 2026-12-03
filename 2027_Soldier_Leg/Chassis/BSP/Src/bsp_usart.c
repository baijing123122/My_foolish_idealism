#include "bsp_usart.h"

//串口双缓冲模式初始化
void DMA_Double_Buffering_Init(uint8_t *rx1_buf,
                               uint8_t *rx2_buf,
                               uint16_t dma_buf_num,
                               UART_HandleTypeDef *huart,
                               DMA_HandleTypeDef *hdma_usart_rx)
{
    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)hdma_usart_rx->Instance;

    // 允许串口产生 DMA 接收请求
    SET_BIT(huart->Instance->CR3, USART_CR3_DMAR);

    // 开启串口空闲中断
    __HAL_UART_CLEAR_IDLEFLAG(huart);

    // 关闭 DMA，并等待关闭完成
    __HAL_DMA_DISABLE(hdma_usart_rx);

    while (stream->CR & DMA_SxCR_EN)
    {
        __HAL_DMA_DISABLE(hdma_usart_rx);
    }

    // H723：接收数据寄存器是 RDR
    stream->PAR =
        (uint32_t)&(huart->Instance->RDR);

    stream->M0AR = (uint32_t)rx1_buf;
    stream->M1AR = (uint32_t)rx2_buf;
    stream->NDTR = dma_buf_num;

    // 从缓冲区 0 开始接收
    CLEAR_BIT(stream->CR, DMA_SxCR_CT);

    // 开启双缓冲模式
    SET_BIT(stream->CR, DMA_SxCR_DBM);

    // 启动 DMA
    __HAL_DMA_ENABLE(hdma_usart_rx);
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
}

void RC_Unable(UART_HandleTypeDef *huart)
{
	__HAL_UART_DISABLE(huart);
}

void RC_Restart(uint16_t dma_buf_num , UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_usart_rx)
{
	__HAL_UART_DISABLE(huart);
	__HAL_DMA_DISABLE(hdma_usart_rx);
    while ((((DMA_Stream_TypeDef *)hdma_usart_rx->Instance)->CR & DMA_SxCR_EN) != 0u) { }
    __HAL_UART_CLEAR_IDLEFLAG(huart);
    __HAL_UART_CLEAR_OREFLAG(huart);
    __HAL_UART_SEND_REQ(huart, UART_RXDATA_FLUSH_REQUEST);

	__HAL_DMA_SET_COUNTER(hdma_usart_rx, dma_buf_num);

	__HAL_DMA_ENABLE(hdma_usart_rx);
	__HAL_UART_ENABLE(huart);

}



