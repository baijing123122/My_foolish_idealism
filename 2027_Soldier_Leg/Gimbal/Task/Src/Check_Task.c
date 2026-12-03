#include "Check_Task.h"

//INCLUDE部分
#include "VT03.h"
#include "Limit_Task.h"
#include "Buzzer.h"
#include "Gimbal_Task.h"
#include "Boost_Task.h"
#include "Board_Can_Task.h"
#include "Vofa.h"
#include "usart.h"
//EXTERN部分

//全局变量定义部分
Link_Sit_t Link_Sit;
Remote_Select_t Remote_Select;
Controlled_State_t Controlled_State;

bool all_ready_flag; //全部线程初始化完成标志 

/*******************************************************************************************************
Check任务初始化
********************************************************************************************************/
void Check_Init(void)
{
	
	//等待其他任务初始化
	while(!aim_ready_flag || !limit_ready_flag || !gimbal_ready_flag || !boost_ready_flag || !board_ready_flag){osDelay(1);}
	
	osDelay(2000);
	
	//提示初始化完成
	while(!Ready_Buzzer_Flag) {Ready_Buzzer();osDelay(1);}
	
	//所有线程初始化完成
	all_ready_flag = 1;
}

/*******************************************************************************************************
Check任务
********************************************************************************************************/
void Check_Task(void)
{
	Check_Peripheral_Link(&Link_Sit,&Gimbal_Motor);
	Check_Control(&Link_Sit,&Controlled_State);
	VOFA_Send_Message(&huart1);
}

/*******************************************************************************************************
根据车体状况进行整车状态设置
********************************************************************************************************/
void Check_Control(Link_Sit_t *link,Controlled_State_t *cs)
{	
	if(link->dt7 && link->vt03) //车体异常 进入异常保护
	{
		*cs = ERO;
		Remote_Select = UNLINK;
	}
	else //无异常
	{
		if(!link->dt7) Remote_Select = DT7;
		else           Remote_Select = VT_03;
		
		if(Remote_Select == DT7) //DT7控制
		{
			if     (switch_is_down(DT7_crtl.rc.s[0])) {*cs = STOP ;}
			else if(switch_is_mid (DT7_crtl.rc.s[0])) {*cs = MOUSE;} 
			else if(switch_is_up  (DT7_crtl.rc.s[0])) {*cs = RC   ;}
		}
		else if(Remote_Select == VT_03) //VT_03控制
		{
			if     (VT03_crtl.mode_sw == 0) {*cs = STOP ;}
			else if(VT03_crtl.mode_sw == 1) {*cs = RC;} 
			else if(VT03_crtl.mode_sw == 2) {*cs = MOUSE;}
		}
	}
}

/*******************************************************************************************************
检测各个外设的连接状态
********************************************************************************************************/

//RC,图传链路丢失         1位0001:RC丢失||1位0010:图传链路丢失
//
//轮毅,关节电机丢失       1位0100:左轮毅电机丢失||1位1000:右轮毅电机丢失
//                        2位0001:id为1的关节电机丢失||2位0010:id为2的关节电机丢失
//												2位0100:id为3的关节电机丢失||2位1000:id为4的关节电机丢失 
//                        
//超电控制板丢失					3位0001:超电通讯丢失
//
//发射机构电机丢失        3位0010:左摩擦轮电机丢失||3位0100:右摩擦轮电机丢失
//                        3位1000:拨盘电机丢失
//                        
//云台电机丢失            4位0001:Yaw电机丢失||4位0010:Pitch电机丢失

void Check_Peripheral_Link(Link_Sit_t *link,Gimbal_Motor_t *cm)
{
	link->dt7 = Check_If_Unchange(DT7_crtl.DT7_link,rc_unlink_t);
	link->vt03 = Check_If_Unchange(        vt_link,vt_unlink_t);
	
	link->shoot[0] = Check_If_Unchange(cm->Dji_3508[0].dji_link,dji_unlink_t);
	link->shoot[1] = Check_If_Unchange(cm->Dji_3508[1].dji_link,dji_unlink_t);
	link->shoot[2] = Check_If_Unchange(cm->Dji_3508[2].dji_link,dji_unlink_t);
	
	link->gimbal[0] = Check_If_Unchange(cm->Dji_6020[0].dji_link,dji_unlink_t);
	link->gimbal[1] = Check_If_Unchange(cm->Dji_6020[1].dji_link,dji_unlink_t);
	
	link->err_num =((uint16_t)link->dt7       << 0)   //dt7
							 | ((uint16_t)link->vt03      << 1)   //vt03
						 | ((uint16_t)link->shoot[0]  << 9)   // 拨盘
             | ((uint16_t)link->shoot[1]  << 10)  // 左摩擦轮
             | ((uint16_t)link->shoot[2]  << 11)  // 右摩擦轮
             | ((uint16_t)link->gimbal[0] << 12)  // Yaw
             | ((uint16_t)link->gimbal[1] << 13); // Pitch}

}

