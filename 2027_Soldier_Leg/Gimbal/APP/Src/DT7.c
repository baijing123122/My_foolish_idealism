#include "DT7.h"

//EXTERN部分
//全局变量定义部分
DT7_Ctrl_t DT7_crtl;
static UART_HandleTypeDef *DT7_uart;
static DMA_HandleTypeDef *DT7_dma;

/*******************************************************************************************************
遥控器初始化
********************************************************************************************************/
//接收原始数据，为18个字节，给了36个字节长度，防止DMA传输越界
static uint8_t sbus_rx_buf[2][SBUS_DT7_BUF_NUM];

void DT7_Init(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_rx)
{
	if (huart == NULL || hdma_rx == NULL || huart->hdmarx != hdma_rx ||
        !IS_DMA_STREAM_INSTANCE(hdma_rx->Instance)) return;

		DT7_uart = huart;
	  DT7_dma  = hdma_rx;
	
    DMA_Double_Buffering_Init(sbus_rx_buf[0], sbus_rx_buf[1],
                              SBUS_DT7_BUF_NUM, huart, hdma_rx);
}


/*******************************************************************************************************
遥控器数据解析(串口接收数据)(DT7)
********************************************************************************************************/
static void DT7_to_Data(volatile const uint8_t *sbus_buf, DT7_Ctrl_t *DT7_crtl)
{
	if (sbus_buf == NULL || DT7_crtl == NULL)
	{
		return;
	}

	DT7_crtl->rc.ch[0] = (sbus_buf[0] | (sbus_buf[1] << 8)) & 0x07ff;        //!< Channel 0
	DT7_crtl->rc.ch[1] = ((sbus_buf[1] >> 3) | (sbus_buf[2] << 5)) & 0x07ff; //!< Channel 1
	DT7_crtl->rc.ch[2] = ((sbus_buf[2] >> 6) | (sbus_buf[3] << 2) |          //!< Channel 2
											 (sbus_buf[4] << 10)) &0x07ff;
	DT7_crtl->rc.ch[3] = ((sbus_buf[4] >> 1) | (sbus_buf[5] << 7)) & 0x07ff; //!< Channel 3
	DT7_crtl->rc.s[0] = ((sbus_buf[5] >> 4) & 0x0003);                       //!< Switch left
	DT7_crtl->rc.s[1] = ((sbus_buf[5] >> 4) & 0x000C) >> 2;                  //!< Switch right
	DT7_crtl->mouse.x = sbus_buf[6] | (sbus_buf[7] << 8);                    //!< Mouse X axis
	DT7_crtl->mouse.y = sbus_buf[8] | (sbus_buf[9] << 8);                    //!< Mouse Y axis
	DT7_crtl->mouse.z = sbus_buf[10] | (sbus_buf[11] << 8);                  //!< Mouse Z axis
	DT7_crtl->mouse.press_l = sbus_buf[12];                                  //!< Mouse Left  Is Press ?
	DT7_crtl->mouse.press_r = sbus_buf[13];                                  //!< Mouse Right Is Press ?
	DT7_crtl->key.v = sbus_buf[14] | (sbus_buf[15] << 8);                    //!< KeyBoard value
	DT7_crtl->rc.ch[4] = sbus_buf[16] | (sbus_buf[17] << 8);                 //NULL

	DT7_crtl->rc.ch[0] -= RC_CH_VALUE_OFFSET;
	DT7_crtl->rc.ch[1] -= RC_CH_VALUE_OFFSET;
	DT7_crtl->rc.ch[2] -= RC_CH_VALUE_OFFSET;
	DT7_crtl->rc.ch[3] -= RC_CH_VALUE_OFFSET;
	DT7_crtl->rc.ch[4] -= RC_CH_VALUE_OFFSET;
	
	//判断遥控器是否离线
	if(DT7_crtl->DT7_link[0]>=1000) DT7_crtl->DT7_link[0]=0;
	else DT7_crtl->DT7_link[0]++;
}

//双缓冲DT7
void DT7_to_Board(UART_HandleTypeDef *huart,
                    DMA_HandleTypeDef *hdma_usart_rx)
{
    DMA_Stream_TypeDef *stream = (DMA_Stream_TypeDef *)hdma_usart_rx->Instance;
	
		if (huart == NULL || hdma_usart_rx == NULL ||
        huart != DT7_uart || hdma_usart_rx != DT7_dma) return;

	
	if(__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_IDLEFLAG(huart);

		if ((stream->CR & DMA_SxCR_CT) == RESET)
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = SBUS_DT7_BUF_NUM - stream->NDTR;
			stream->NDTR = SBUS_DT7_BUF_NUM;
			stream->CR |= DMA_SxCR_CT;

			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == DT7_FRAME_LENGTH)
			{
				DT7_to_Data(sbus_rx_buf[0], &DT7_crtl);
			}
		}
		else
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = SBUS_DT7_BUF_NUM - stream->NDTR;
			stream->NDTR = SBUS_DT7_BUF_NUM;
			stream->CR &= ~(DMA_SxCR_CT);
			
			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == DT7_FRAME_LENGTH)
			{
				DT7_to_Data(sbus_rx_buf[1], &DT7_crtl);
			}
		}
	}
} 

