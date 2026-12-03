#include "Can_Feedback.h"

/*
     Forward
    0       1 (3508)
				0 (YAW 6020)
						1 (PITCH 6020)
*/

//INCLUDE部分
#include "Gimbal_Task.h"
//全局变量定义部分
Gimbal_Motor_t Gimbal_Motor;
Down_Cboard_Info_t Down_Cboard_Info;

/*******************************************************************************************************
接收电机的反馈值并处理(CAN1)
********************************************************************************************************/
static void Board_Receive(FDCAN_HandleTypeDef *hcan)
{
	static uint8_t Rx_Data1[8];
	static FDCAN_RxHeaderTypeDef CAN1_RxHeader;
	
	HAL_StatusTypeDef RxState;
	RxState = HAL_FDCAN_GetRxMessage(hcan,FDCAN_RX_FIFO1,&CAN1_RxHeader,Rx_Data1);
	
	if(RxState!=HAL_OK) return;

	switch(CAN1_RxHeader.Identifier)
	{
		case 0x104:
		{
			if(break_chassis_flag)
			Down_Cboard_Info.fall_flag  = 0;
			else 
//			Down_Cboard_Info.fall_flag  = Rx_Data1[0]&0x01;
			Down_Cboard_Info.fall_flag  = 0;

			
			Down_Cboard_Info.enem_color = Rx_Data1[0]&0x02;
			
			Down_Cboard_Info.heat_limit    = Rx_Data1[1];
			Down_Cboard_Info.barrel_heat   = Rx_Data1[2];
			Down_Cboard_Info.cooling_value = Rx_Data1[3];
			
			Down_Cboard_Info.initial_speed = (float)((int16_t)(Rx_Data1[4] << 8 | Rx_Data1[5]))/1000.f;
			Down_Cboard_Info.down_dyaw     = (float)((int16_t)(Rx_Data1[6] << 8 | Rx_Data1[7]))/1000.f;
			return;
		}
		default:
		{
			break;
		}
	}
}

/*******************************************************************************************************
接收电机的反馈值并处理(CAN2)
********************************************************************************************************/
static void Motor_Receive(FDCAN_HandleTypeDef *hcan, uint32_t fifo)
{
	static uint8_t Rx_Data2[8]; 
  static FDCAN_RxHeaderTypeDef CAN2_RxHeader;
	
	HAL_StatusTypeDef RxState;
	RxState=HAL_FDCAN_GetRxMessage(hcan,fifo,&CAN2_RxHeader,Rx_Data2);

	if(RxState!=HAL_OK) return;
		
	switch(CAN2_RxHeader.Identifier)
	{
		case 0x205://YAW
		{
			if(hcan->Instance == FDCAN1) Get_Motor_Measure(&Gimbal_Motor.Dji_6020[0],Rx_Data2);
			break;
		}
		case 0x207://PITCH
		{
			if(hcan->Instance == FDCAN1) Get_Motor_Measure(&Gimbal_Motor.Dji_6020[1],Rx_Data2);
			break;
		}
		case 0x201://拨盘
		{
			if(hcan->Instance == FDCAN2) Get_Motor_Measure(&Gimbal_Motor.Dji_3508[0],Rx_Data2);
			break;
		}
		case 0x202://摩擦轮左
		{
			if(hcan->Instance == FDCAN2) Get_Motor_Measure(&Gimbal_Motor.Dji_3508[1],Rx_Data2);
			break;
		}
		case 0x203://摩擦轮右
		{
			if(hcan->Instance == FDCAN2) Get_Motor_Measure(&Gimbal_Motor.Dji_3508[2],Rx_Data2);
			break;
		}
		default:
		{
			break;
		}
	}
}



void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t flags)
{
    if (!(flags & FDCAN_IT_RX_FIFO0_NEW_MESSAGE)) return;
    if (hfdcan->Instance == FDCAN1) Motor_Receive(hfdcan, FDCAN_RX_FIFO0);
}
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t flags)
{
    if (!(flags & FDCAN_IT_RX_FIFO1_NEW_MESSAGE)) return;
    if (hfdcan->Instance == FDCAN2) Motor_Receive(hfdcan, FDCAN_RX_FIFO1);
    else if (hfdcan->Instance == FDCAN3) Board_Receive(hfdcan);
}