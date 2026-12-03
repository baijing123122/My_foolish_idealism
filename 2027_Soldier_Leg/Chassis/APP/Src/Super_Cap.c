#include "Super_Cap.h"

//全局变量定义部分
float Input_Power;
volatile pm_od_t pm_od;

/*******************************************************************************************************
设定功率值
********************************************************************************************************/
//save_flag 
//0x0000：指令不保存至EEPROM
//0x0001：  指令保存至EEPROM
void Pm_Power_Set(FDCAN_HandleTypeDef *hcan,uint16_t power,uint8_t save_flag)
{
	uint8_t data[4];
	
	data[0] = (uint8_t)(power >>    8);
	data[1] = (uint8_t)(power &  0xFF);
	data[2] = 0x00;
	data[3] = (save_flag == 0x01);			
	
	FDCAN_CLASSIC_TxMessage(hcan,0x601,0x04,data);
}

/*******************************************************************************************************
设定电压值
********************************************************************************************************/
//save_flag 
//0x0000：指令不保存至EEPROM
//0x0001：  指令保存至EEPROM
void Pm_Voltage_Set(FDCAN_HandleTypeDef *hcan,uint16_t voltage,uint8_t save_flag)
{
	uint8_t data[4];

	data[0] = (uint8_t)(voltage >>    8);
	data[1] = (uint8_t)(voltage &  0xFF);
	data[2] = 0x00;
	data[3] = (save_flag == 0x01);			
	
	FDCAN_CLASSIC_TxMessage(hcan,0x602,0x04,data);
}

/*******************************************************************************************************
使用远程帧发送功率的标识符
********************************************************************************************************/
void Can_Power_Read(FDCAN_HandleTypeDef *hcan) //远程帧
{
	FDCAN_TxHeaderTypeDef power_tx_message = {0};
	uint8_t power_can_send_data[8] = {0};
	power_tx_message.Identifier = 0x612;          // 发送相应的标识符
	power_tx_message.IdType   = FDCAN_STANDARD_ID;     // 标准帧           
	power_tx_message.TxFrameType   = FDCAN_REMOTE_FRAME; // 远程帧           
	power_tx_message.DataLength = FDCAN_DLC_BYTES_0;
	
	power_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
    power_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
    HAL_FDCAN_AddMessageToTxFifoQ(hcan, &power_tx_message, power_can_send_data);
}

/*******************************************************************************************************
使用远程帧发送错误的标识符
********************************************************************************************************/
void Can_Err_Read(FDCAN_HandleTypeDef *hfdcan) //远程帧
{
	FDCAN_TxHeaderTypeDef power_tx_message = {0};
	uint8_t power_can_send_data[8] = {0};
	power_tx_message.Identifier = 0x610;          // 发送相应的标识符
	power_tx_message.IdType   = FDCAN_STANDARD_ID;     // 标准帧           
	power_tx_message.TxFrameType   = FDCAN_REMOTE_FRAME; // 远程帧          
	power_tx_message.DataLength = FDCAN_DLC_BYTES_0;
	
	power_tx_message.FDFormat = FDCAN_CLASSIC_CAN;
    power_tx_message.BitRateSwitch = FDCAN_BRS_OFF;
    HAL_FDCAN_AddMessageToTxFifoQ(hfdcan, &power_tx_message, power_can_send_data);
}
