#include "Check_Task.h"
bool all_ready_flag = false;
Link_Sit_t Link_Sit;
Remote_Select_t Remote_Select = UNLINK;
Controlled_State_t Controlled_State = STOP;

//INCLUDE部分
#include "Ins_Task.h"
#include "Vofa.h"
#include "usart.h"
#include "Buzzer.h"
#include "DT7.h"
#include "VT03.h"

/*******************************************************************************************************
Check任务初始化
********************************************************************************************************/
void Check_Init(void)
{
	while(!Ins_ready_flag) {osDelay(1);}

		//提示初始化完成
	while(!Ready_Buzzer_Flag) {Ready_Buzzer();osDelay(1);}

  all_ready_flag = true;
	Check_H723();

}

/*******************************************************************************************************
Check任务
********************************************************************************************************/
void Check_Task(void)
{
	Check_Peripheral_Link(&Link_Sit,&Chassis_Motor);
	Check_Control(&Link_Sit,&Controlled_State);
	VOFA_Send_Message(&huart8);
}

//判断某一类板间报文最近有没有正常收到
static bool Board_Frame_Online(const volatile Board_Rx_Frame_t *frame)
{
    uint32_t last_rx_tick;

    if (!frame->received)
    {
        return false;    //检查上电后是否收到过报文
    }

    // 先读取接收时间，再读取当前时间，避免中断刷新造成时间倒置。
    last_rx_tick = frame->last_rx_tick;

    return (uint32_t)(HAL_GetTick() - last_rx_tick) < Board_Rx_unlink; //返回一个true/false
}



/*******************************************************************************************************
根据车体状况进行整车状态设置
********************************************************************************************************/
void Check_Control(Link_Sit_t *link, Controlled_State_t *cs)
{
    uint16_t up_err;
    Remote_Select_t remote = UNLINK;
    Controlled_State_t state = ERO;

    // 本次轮电机或关节失联，或者上板状态帧超时。
    if ((link->err_num & 0x00FCU) != 0 ||
        !Board_Frame_Online(&Board_Rx_Link.status))
    {
        *cs = ERO;
        Remote_Select = UNLINK;
        return;
    }

    up_err = Up_Cboard_Info.up_err_num;

    // 上板在线时，还必须确认 Yaw 电机反馈有效。
    // 编码器原始值应在 0～8191。
    if ((up_err & UP_YAW_OFFLINE) != 0U ||
        Up_Cboard_Info.ecd_yaw_6020 > 8191.0f)
    {
        *cs = ERO;
        Remote_Select = UNLINK;
        return;
    }

    // 保留现有 DT7 优先策略。
    // 上板报告遥控器在线，并且该遥控器的板间帧也未超时。
    if ((up_err & UP_DT7_OFFLINE) == 0U &&
        Board_Frame_Online(&Board_Rx_Link.dt7))
    {
        remote = DT7;

        if (switch_is_down(DT7_crtl.rc.s[0]))
        {
            state = STOP;
        }
        else if (switch_is_mid(DT7_crtl.rc.s[0]))
        {
            state = MOUSE;
        }
        else if (switch_is_up(DT7_crtl.rc.s[0]))
        {
            state = RC;
        }
    }
		
    else if ((up_err & UP_VT03_OFFLINE) == 0U &&
             Board_Frame_Online(&Board_Rx_Link.vt03))
    {
        remote = VT_03;

        if (VT03_crtl.mode_sw == 0)
        {
            state = STOP;
        }
        else if (VT03_crtl.mode_sw == 1)
        {
            state = RC;
        }
        else if (VT03_crtl.mode_sw == 2)
        {
            state = MOUSE;
        }
    }

    // 没有可用输入源或档位非法时，保持默认的 ERO。
    if (state == ERO)
    {
        remote = UNLINK;
    }

    Remote_Select = remote;
    *cs = state;
}

/*******************************************************************************************************
检测各个外设的连接状态
********************************************************************************************************/

//RC,图传链路丢失          1位0001:RC丢失||1位0010:图传链路丢失
//
//轮毅,关节电机丢失        1位0100:左轮毅电机丢失||1位1000:右轮毅电机丢失
//                        2位0001:id为1的关节电机丢失||2位0010:id为2的关节电机丢失
//												2位0100:id为3的关节电机丢失||2位1000:id为4的关节电机丢失 
//                              
//超电,发射机构电机丢失    3位0001:左摩擦轮电机丢失||3位0010:右摩擦轮电机丢失
//                        3位0100:拨盘电机丢失
//                        3位1000:超电通讯丢失
//
//云台电机丢失            4位0001:Yaw电机丢失||4位0010:Pitch电机丢失

void Check_Peripheral_Link(Link_Sit_t *link,Chassis_Motor_t *cm)
{
	static int i;

	for(i=0;i<=3;i++)
	{
		link->joint[i] = Check_If_Unchange(cm->DM_8009[i].dm_link,dm_unlink_t);
	}
	for(i=0;i<=1;i++)
	{
		link->wheel[i] = Check_If_Unchange(cm->Dji_3508[i].dji_link,dji_unlink_t);
	}
	
	link->err_num = ( (link->wheel[0]<<2) + (link->wheel[1]<<3)+
	                 (link->joint[0]<<4) + (link->joint[1]<<5) 
	                + (link->joint[2]<<6) + (link->joint[3]<<7) ) | Up_Cboard_Info.up_err_num;						
}


volatile uint32_t Reset_Raw;
volatile uint8_t  Reset_Soft; // 软件复位
volatile uint8_t  Reset_Por;  // 上电复位
volatile uint8_t  Reset_Bor;  // 欠压复位标志

void Check_H723(void)
{
    Reset_Raw = RCC->RSR; // 所有复位标志的集合

    Reset_Soft = (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST) != RESET); 
    Reset_Por  = (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) != RESET);
    Reset_Bor  = (__HAL_RCC_GET_FLAG(RCC_FLAG_BORRST) != RESET);
			
		/*
				Reset_Soft	1 / 0	 有 / 无软件复位标志
				Reset_Por	  1 / 0	 有 / 无上电复位标志
				Reset_Bor	  1 / 0	 有 / 无欠压复位标志
		*/
		
    // 全部记录完再清除
    __HAL_RCC_CLEAR_RESET_FLAGS();
}

