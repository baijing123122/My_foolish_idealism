#include "STP23.h"
#include "bsp_usart.h"

volatile STP23_Data_t STP23_Data_L;
volatile STP23_Data_t STP23_Data_R;

//接收原始数据，为47个字节，给了94个字节长度，防止DMA传输越界
uint8_t STP23_Rx_Buf_L[2][STP23_BUF_NUM];
uint8_t STP23_Rx_Buf_R[2][STP23_BUF_NUM];

void STP_Init(UART_HandleTypeDef *huart,
			  DMA_HandleTypeDef *hdma_rx,
			  uint8_t *rx_buf0, 
			  uint8_t *rx_buf1)
{
	if (huart == NULL || hdma_rx == NULL || rx_buf0 == NULL || rx_buf1 == NULL || huart->hdmarx != hdma_rx ||
        !IS_DMA_STREAM_INSTANCE(hdma_rx->Instance)) return;
   
		DMA_Double_Buffering_Init(rx_buf0, rx_buf1,
                                  STP23_BUF_NUM, huart, hdma_rx);
}


static void STP23_to_Data(const uint8_t *buf,
						  volatile STP23_Data_t *stp23)
{
    uint8_t i;
    uint8_t offset;

    if (buf == NULL || stp23 == NULL)
    {
        return;
    }

    // 温度 ADC 原始值
    stp23->temperature_raw = buf[2] | (buf[3] << 8);

    // 起始角度，单位 0.01 度
    stp23->start_angle_raw = buf[4] | (buf[5] << 8);

    // 解析 12 个测量点(每个测量点由距离低字节，距离高字节和信号强度组成)
    for (i = 0; i < 12; ++i)
    {
        offset = 6 + 3 * i;

        stp23->point[i].distance_mm =buf[offset] | (buf[offset + 1] << 8);

        stp23->point[i].intensity = buf[offset + 2];
    }

    // 结束角度，单位 0.01 度 
    stp23->end_angle_raw = buf[42] | (buf[43] << 8);

    // 时间戳，单位 ms
    stp23->timestamp_ms = buf[44] | (buf[45] << 8);


}

void STP23_to_Board(UART_HandleTypeDef *huart,
                    DMA_HandleTypeDef *hdma_usart_rx,
					uint8_t *rx_buf0, 
					uint8_t *rx_buf1,
					volatile STP23_Data_t *stp23)
{
    DMA_Stream_TypeDef *stream;
    if (huart == NULL || hdma_usart_rx == NULL || rx_buf0 == NULL ||
        rx_buf1 == NULL || stp23 == NULL) return;
    stream = (DMA_Stream_TypeDef *)hdma_usart_rx->Instance;

	if(__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_IDLEFLAG(huart);

		if ((stream->CR & DMA_SxCR_CT) == RESET)
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = STP23_BUF_NUM - stream->NDTR;
			stream->NDTR = STP23_BUF_NUM;
			stream->CR |= DMA_SxCR_CT;

			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == STP23_FRAME_LEN)
			{
				STP23_to_Data(rx_buf0, stp23);
			}
		}
		else
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = STP23_BUF_NUM - stream->NDTR;
			stream->NDTR = STP23_BUF_NUM;
			stream->CR &= ~(DMA_SxCR_CT);
			
			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == STP23_FRAME_LEN)
			{
				STP23_to_Data(rx_buf1, stp23);
			}
		}
	}
}
