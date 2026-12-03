#ifndef STP23_H
#define STP23_H

#include <stdint.h>
#include "main.h"

//CRC校验先放一下，等一下在写

#define STP23_POINT_NUM  12u //一整帧数据共有12个测量点（即会传来12各个距离）
#define STP23_FRAME_LEN  47u //一整帧数据的总长度
#define STP23_BUF_NUM 94u    //缓冲区容量

typedef struct
{
    uint16_t distance_mm;     /* 距离，单位 mm，保留原始值 */
    uint8_t intensity;        /* 原始信号强度，0~255 */
} STP23_Point_t;

typedef struct
{
    STP23_Point_t point[STP23_POINT_NUM];
    uint16_t temperature_raw; /* 温度 ADC 原始值，不是摄氏度 */
    uint16_t start_angle_raw; /* 虚拟角度，单位 0.01 度，非扫描方向 */ 
    uint16_t end_angle_raw;                                           // （这个数据手册上说没什么用，太垃圾了……）
    uint16_t timestamp_ms;    /* 传感器时间戳，会回绕，不是 MCU 时钟 */
    uint16_t distance_mm;     /* 本帧非零距离的整数平均值，仅供观察 */
    uint8_t nonzero_count;    /* 本帧非零距离点数，0 表示平均值不可用 */ 

    uint32_t crc_error_count; /* 候选帧校验失败次数 */
} STP23_Data_t;

extern volatile STP23_Data_t STP23_Data_L;
extern volatile STP23_Data_t STP23_Data_R;

extern uint8_t STP23_Rx_Buf_L[2][STP23_BUF_NUM];
extern uint8_t STP23_Rx_Buf_R[2][STP23_BUF_NUM];

void STP_Init(UART_HandleTypeDef *huart, 
              DMA_HandleTypeDef *hdma_rx,
              uint8_t *rx_buf0, 
              uint8_t *rx_buf1);

void STP23_to_Board(UART_HandleTypeDef *huart, 
                    DMA_HandleTypeDef *hdma_usart_rx,
                    uint8_t *rx_buf0, 
                    uint8_t *rx_buf1, 
                    volatile STP23_Data_t *stp23);

#endif
