#include "BMI088Middleware.h"
#include "main.h"

SPI_HandleTypeDef *BMI088_SPI;

//加速度计片选控制
void BMI088_ACCEL_NS_L(void)
{
    HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_RESET);
}
void BMI088_ACCEL_NS_H(void)
{
    HAL_GPIO_WritePin(CS1_ACCEL_GPIO_Port, CS1_ACCEL_Pin, GPIO_PIN_SET);
}

//陀螺仪片选控制
void BMI088_GYRO_NS_L(void)
{
    HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_RESET);
}
void BMI088_GYRO_NS_H(void)
{
    HAL_GPIO_WritePin(CS1_GYRO_GPIO_Port, CS1_GYRO_Pin, GPIO_PIN_SET);
}

//通过 SPI 发送一个字节，同时接收一个字节。
uint8_t BMI088_read_write_byte(uint8_t txdata)
{
    uint8_t rx_data = 0xFF;
    if (HAL_SPI_TransmitReceive(BMI088_SPI, &txdata, &rx_data, 1, 1000) != HAL_OK)
        return 0xFF;
    return rx_data;
}
