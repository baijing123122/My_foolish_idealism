#include "Can_Feedback.h"

/*
     Forward
	0       2    DM_8009
            
   0         1   DJI_3508

    1       3    DM_8009
*/

//全局变量定义部分
Chassis_Motor_t Chassis_Motor;
Up_Cboard_Info_t Up_Cboard_Info;

volatile Board_Rx_Link_t Board_Rx_Link = {0};

/*******************************************************************************************************
接收电机的反馈值并处理(CAN1)（四个8009）
********************************************************************************************************/
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hcan, uint32_t RxFifo0ITs)
{
	static uint8_t Rx_Data1[64];
	static FDCAN_RxHeaderTypeDef CAN1_RxHeader;
	
	HAL_StatusTypeDef RxState;
    if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0u) { return; }
	RxState = HAL_FDCAN_GetRxMessage(hcan,FDCAN_RX_FIFO0,&CAN1_RxHeader,Rx_Data1);
	
	if (RxState != HAL_OK) { return; }
		
    if (CAN1_RxHeader.IdType != FDCAN_STANDARD_ID ||
        CAN1_RxHeader.RxFrameType != FDCAN_DATA_FRAME ||
        CAN1_RxHeader.DataLength > FDCAN_DLC_BYTES_8) { return; }

	switch(CAN1_RxHeader.Identifier)
	{
		
		//DM_8009数据
		case 0x10:
		{
			Receive_Motor_Data(&Chassis_Motor.DM_8009[0],Rx_Data1,DM8009);
			break;
		}
		case 0x20:
		{
			Receive_Motor_Data(&Chassis_Motor.DM_8009[1],Rx_Data1,DM8009);
			break;
		}

		
		//DM_8009数据
		case 0x30:
		{
			Receive_Motor_Data(&Chassis_Motor.DM_8009[2],Rx_Data1,DM8009);
			break;
		}
		case 0x40:
		{
			Receive_Motor_Data(&Chassis_Motor.DM_8009[3],Rx_Data1,DM8009);
			break;
		}

		default:
		{
			break;
		}
	}
}

// CAN2：接收两个 3508
static void CAN2_Receive(FDCAN_HandleTypeDef *hcan)
{
    static uint8_t Rx_Data2[64]; 
    static FDCAN_RxHeaderTypeDef CAN2_RxHeader;
	
	HAL_StatusTypeDef RxState;
	RxState=HAL_FDCAN_GetRxMessage(hcan,FDCAN_RX_FIFO1,&CAN2_RxHeader,Rx_Data2);

	if (RxState != HAL_OK) { return; }
		
    if (CAN2_RxHeader.IdType != FDCAN_STANDARD_ID ||
        CAN2_RxHeader.RxFrameType != FDCAN_DATA_FRAME ||
        CAN2_RxHeader.DataLength > FDCAN_DLC_BYTES_8) { return; }

	switch(CAN2_RxHeader.Identifier)
	{

		//DJI_3508数据
		case 0x201:
		{
			Get_Motor_Measure(&Chassis_Motor.Dji_3508[1],Rx_Data2);
			break;
		}
		case 0x202:
		{
			Get_Motor_Measure(&Chassis_Motor.Dji_3508[0],Rx_Data2);
			break;
		}


		default:
		{
			break;
		}
	}
}

// CAN3：接收头顶板与超电
static void CAN3_Receive(FDCAN_HandleTypeDef *hcan)
{
    static uint8_t Rx_Data3[64]; 
    static FDCAN_RxHeaderTypeDef CAN3_RxHeader;
	
	HAL_StatusTypeDef RxState;
	RxState=HAL_FDCAN_GetRxMessage(hcan,FDCAN_RX_FIFO1,&CAN3_RxHeader,Rx_Data3);

	if (RxState != HAL_OK) { return; }
		
    if (CAN3_RxHeader.IdType != FDCAN_STANDARD_ID ||
        CAN3_RxHeader.RxFrameType != FDCAN_DATA_FRAME ||
        CAN3_RxHeader.DataLength > FDCAN_DLC_BYTES_8) { return; }

	switch(CAN3_RxHeader.Identifier)
	{
		//DT7数据
		case 0x080:
		{
			// 板间协议固定为8字节，短帧不更新控制数据
			if (CAN3_RxHeader.DataLength != FDCAN_DLC_BYTES_8) { break; }
			DT7_crtl.rc.ch[1]  = (int16_t)(Rx_Data3[0] << 8 | Rx_Data3[1]);
			DT7_crtl.rc.ch[4]  = (int16_t)(Rx_Data3[2] << 8 | Rx_Data3[3]);
			DT7_crtl.key.v     = (Rx_Data3[4] << 8 | Rx_Data3[5]);
			DT7_crtl.rc.s[0]   =  Rx_Data3[6];
			DT7_crtl.rc.s[1]   =  Rx_Data3[7];
			
			Board_Rx_Link.dt7.last_rx_tick = HAL_GetTick(); //记个时
			Board_Rx_Link.dt7.received = true;
			
			break;
		}
		
		//VT03数据
		case 0x120:
		{
			// 板间协议固定为8字节，短帧不更新控制数据
			if (CAN3_RxHeader.DataLength != FDCAN_DLC_BYTES_8) { break; }
			VT03_crtl.key                      = (Rx_Data3[0] << 8 | Rx_Data3[1]);
			VT03_crtl.mode_sw                  =  Rx_Data3[2];
			// 与云台Send_VT03保持一致：通道、拨轮均为原始11位值
			VT03_crtl.ch_1                     = (Rx_Data3[3] << 8 | Rx_Data3[4]);
			VT03_crtl.wheel                    = (Rx_Data3[5] << 8 | Rx_Data3[6]);
			VT03_crtl.pause                    =  Rx_Data3[7];
			
			Board_Rx_Link.vt03.last_rx_tick = HAL_GetTick();
			Board_Rx_Link.vt03.received = true;
			
			break;
		}
		
		//上板数据
		case 0x160:
		{
			// 板间协议固定为8字节，短帧不更新控制数据
			if (CAN3_RxHeader.DataLength != FDCAN_DLC_BYTES_8) { break; }
			Up_Cboard_Info.up_err_num          = (Rx_Data3[0] << 8 | Rx_Data3[1]);
			Up_Cboard_Info.ecd_yaw_6020        = (Rx_Data3[2] << 8 | Rx_Data3[3]);
			Up_Cboard_Info.Auto_Aim_Flag       =  Rx_Data3[4]&0x01;
			Up_Cboard_Info.Single_Flag		     =  (Rx_Data3[4] >> 1)&0x01;
			Up_Cboard_Info.Friction_Status     =  Rx_Data3[5]&0x01;
			Up_Cboard_Info.Break_Chassis_Flag  =  (Rx_Data3[5] >> 1)&0x01;
			DT7_crtl.rc.ch[0] 				   = (int16_t)(Rx_Data3[6] << 8 | Rx_Data3[7]);
			
			Board_Rx_Link.status.last_rx_tick = HAL_GetTick();
			Board_Rx_Link.status.received = true;		
			
			break;
		}
		
		//超电数据
		case 0x612:
		{
			pm_od.p_out = (uint16_t)(Rx_Data3[0] << 8 | Rx_Data3[1]);
			pm_od.v_out = (uint16_t)(Rx_Data3[2] << 8 | Rx_Data3[3]);
			pm_od.i_out = (uint16_t)(Rx_Data3[4] << 8 | Rx_Data3[5]);
			break;
		}
		case 0x610:
		{
			pm_od.sta_code.all = (uint16_t)(Rx_Data3[0] << 8 | Rx_Data3[1]);	
			pm_od.err_code     = (uint16_t)(Rx_Data3[2] << 8 | Rx_Data3[3]);
			break;
		}
		
		
	}

}

/*******************************************************************************************************
接收电机的反馈值并处理(CAN2/3)（2个3508 + 板件通讯）
********************************************************************************************************/
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hcan,
                               uint32_t RxFifo1ITs)
{
    if (hcan == NULL) return;
    if ((RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0u)
        return;

    if (hcan->Instance == FDCAN2)
    {
        CAN2_Receive(hcan);
    }
    else if (hcan->Instance == FDCAN3)
    {
        CAN3_Receive(hcan);
    }
}
