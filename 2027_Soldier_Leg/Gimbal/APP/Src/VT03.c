#include "VT03.h"
#include "bsp_usart.h"

static UART_HandleTypeDef *VT03_uart;
static DMA_HandleTypeDef *VT03_dma;

VT03_Ctrl_t VT03_crtl;
int VT03_link[3];//遥控器连接检测数组

int vt_link[3] = {0, 0, 0}; // 有效帧计数，供外部周期比较判断离线。

// 一帧 21 字节，每个缓冲区留两帧空间；保留原工程 DMA 可访问的 SRAM 地址。
static uint8_t VT03_Rx_Buf[2][VT03_RX_BUF_NUM] __attribute__((at(0x30001800)));

/*******************************************************************************************************
VT03 初始化
*******************************************************************************************************/
void VT03_Init(UART_HandleTypeDef *huart, DMA_HandleTypeDef *hdma_rx)
{
    if (huart == NULL || hdma_rx == NULL || huart->hdmarx != hdma_rx ||
        !IS_DMA_STREAM_INSTANCE(hdma_rx->Instance))
    {
        return;
    }

    VT03_uart = huart;
    VT03_dma = hdma_rx;
DMA_Double_Buffering_Init(VT03_Rx_Buf[0], VT03_Rx_Buf[1],
                         VT03_RX_BUF_NUM, huart, hdma_rx);}

// 手册规定 CRC-16/CCITT-FALSE：0x1021、初值 0xFFFF、不反转、无最终异或。
// 与裁判系统常用的反射 CRC 算法不同，不调用工程原有 CRC16_Verify()。
static uint16_t VT03_CRC16(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFFu;
    uint16_t i;
    uint8_t bit;

    for (i = 0u; i < length; ++i)
    {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (bit = 0u; bit < 8u; ++bit)
        {
            if ((crc & 0x8000u) != 0u)
                crc = (uint16_t)((crc << 1) ^ 0x1021u);
            else
                crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/*******************************************************************************************************
VT03 数据解析：按手册位偏移读取，不依赖编译器位域布局，不直接 memcpy 整个结构体。
摇杆与拨轮保留原始值 364～1684，中位 1024；控制时可转 int16_t 后减去 1024。
*******************************************************************************************************/
static void VT03_to_Data(const uint8_t *vt_buf, VT03_Ctrl_t *VT03_ctrl)
{
    uint16_t received_crc;

    if (vt_buf == NULL || VT03_ctrl == NULL)
        return;
    if (vt_buf[0] != VT03_SOF_1 || vt_buf[1] != VT03_SOF_2)
        return;

    // CRC 覆盖前 19 字节，帧尾按低字节、高字节组成 16 位数。
    received_crc = (uint16_t)(vt_buf[19] | ((uint16_t)vt_buf[20] << 8));
    if (VT03_CRC16(vt_buf, VT03_FRAME_LENGTH - 2u) != received_crc)
        return;

    VT03_ctrl->sof_1 = vt_buf[0];
    VT03_ctrl->sof_2 = vt_buf[1];
    VT03_ctrl->ch_0 = (vt_buf[2] | ((uint16_t)vt_buf[3] << 8)) & 0x07FFu;
    VT03_ctrl->ch_1 = ((vt_buf[3] >> 3) | ((uint16_t)vt_buf[4] << 5)) & 0x07FFu;
    VT03_ctrl->ch_2 = ((vt_buf[4] >> 6) | ((uint16_t)vt_buf[5] << 2) |
                 ((uint16_t)vt_buf[6] << 10)) & 0x07FFu;
    VT03_ctrl->ch_3 = ((vt_buf[6] >> 1) | ((uint16_t)vt_buf[7] << 7)) & 0x07FFu;
    VT03_ctrl->mode_sw = (vt_buf[7] >> 4) & 0x03u; // C=0，N=1，S=2。
    VT03_ctrl->pause = (vt_buf[7] >> 6) & 0x01u;
    VT03_ctrl->fn_1 = (vt_buf[7] >> 7) & 0x01u;
    VT03_ctrl->fn_2 = vt_buf[8] & 0x01u;
    VT03_ctrl->wheel = ((vt_buf[8] >> 1) | ((uint16_t)vt_buf[9] << 7)) & 0x07FFu;
    VT03_ctrl->trigger = (vt_buf[9] >> 4) & 0x01u;

    VT03_ctrl->mouse_x = (int16_t)(vt_buf[10] | ((uint16_t)vt_buf[11] << 8));
    VT03_ctrl->mouse_y = (int16_t)(vt_buf[12] | ((uint16_t)vt_buf[13] << 8));
    VT03_ctrl->mouse_z = (int16_t)(vt_buf[14] | ((uint16_t)vt_buf[15] << 8));
    VT03_ctrl->mouse_left = vt_buf[16] & 0x03u;
    VT03_ctrl->mouse_right = (vt_buf[16] >> 2) & 0x03u;
    VT03_ctrl->mouse_middle = (vt_buf[16] >> 4) & 0x03u;
    VT03_ctrl->key = (uint16_t)(vt_buf[17] | ((uint16_t)vt_buf[18] << 8));
    VT03_ctrl->crc16 = received_crc;

  // 只有帧头和 CRC 都正确，才认为收到了一帧有效数据。
	//判断遥控器是否离线
	if (vt_link[0] >= 1000) vt_link[0] = 0; else vt_link[0]++;
}

/*******************************************************************************************************
双缓冲VT03
*******************************************************************************************************/
void VT03_to_Board(UART_HandleTypeDef *huart,
                    DMA_HandleTypeDef *hdma_usart_rx)
{
    DMA_Stream_TypeDef *stream;
    
	if (huart == NULL || hdma_usart_rx == NULL ||
        huart != VT03_uart || hdma_usart_rx != VT03_dma) return;
    
		stream = (DMA_Stream_TypeDef *)hdma_usart_rx->Instance;
	
	if(__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
	{
		static uint16_t this_time_rx_len = 0;

		__HAL_UART_CLEAR_IDLEFLAG(huart);

		if ((stream->CR & DMA_SxCR_CT) == RESET)
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = VT03_RX_BUF_NUM - stream->NDTR;
			stream->NDTR = VT03_RX_BUF_NUM;
			stream->CR |= DMA_SxCR_CT;

			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == VT03_FRAME_LENGTH)
			{
				VT03_to_Data(VT03_Rx_Buf[0], &VT03_crtl);
			}
		}
		else
		{
			__HAL_DMA_DISABLE(hdma_usart_rx);
            while ((stream->CR & DMA_SxCR_EN) != 0u) { }

			this_time_rx_len = VT03_RX_BUF_NUM - stream->NDTR;
			stream->NDTR = VT03_RX_BUF_NUM;
			stream->CR &= ~(DMA_SxCR_CT);
			
			__HAL_DMA_ENABLE(hdma_usart_rx);

			if(this_time_rx_len == VT03_FRAME_LENGTH)
			{
				VT03_to_Data(VT03_Rx_Buf[1], &VT03_crtl);
			}
		}
	}
}

