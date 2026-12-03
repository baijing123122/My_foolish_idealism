#include "Board_Can_Task.h"
#include "Boost_Task.h"

//全局变量定义部分
bool board_ready_flag; //当前线程初始化完成标志 

/*******************************************************************************************************
Board_Can任务初始化
********************************************************************************************************/
void Board_Can_Init(void)
{
	board_ready_flag = 1;
	
	while(!all_ready_flag) {osDelay(1);}
}

/*******************************************************************************************************
Board_Can任务
********************************************************************************************************/
void Board_Can_Task(void)
{
	Send_DT7();
	Send_VT03();
	osDelay(1);
	Send_Message();
}

/*******************************************************************************************************
向下板发送遥控器信息
********************************************************************************************************/
void Send_DT7(void)
{
	uint8_t Data[8];
	
	Data[0] = DT7_crtl.rc.ch[1]>>8;
	Data[1] = DT7_crtl.rc.ch[1]&0x00FF;
	Data[2] = DT7_crtl.rc.ch[4]>>8;
	Data[3] = DT7_crtl.rc.ch[4]&0x00FF;
	Data[4] = DT7_crtl.key.v>>8;
	Data[5] = DT7_crtl.key.v&0x00FF;
	Data[6] = DT7_crtl.rc.s[0];	
	Data[7] = DT7_crtl.rc.s[1];
	
	FDCAN_CLASSIC_TxMessage(&hfdcan3,0x080,8,Data);
}

/*******************************************************************************************************
板间通讯
********************************************************************************************************/
void Send_Message(void)
{
	uint8_t Data[8];
	
	Data[0] = Link_Sit.err_num>>8;
	Data[1] = Link_Sit.err_num&0x00FF;
	Data[2] = Gimbal_Motor.Dji_6020[0].ecd>>8;
	Data[3] = Gimbal_Motor.Dji_6020[0].ecd&0x00FF;
	Data[4] = ((aim_rx.mode==2) << 0) + (Flag.Single_Flag << 1); //自瞄标志位 单发标志
	Data[5] = (Shoot_Condition << 0) + (break_chassis_flag << 1);//开火状态 底盘脱离云台
	Data[6] = DT7_crtl.rc.ch[0]>>8;
	Data[7] = DT7_crtl.rc.ch[0]&0x00FF;

	FDCAN_CLASSIC_TxMessage(&hfdcan3,0x160,8,Data);
}

void Send_VT03(void)
{
	uint8_t Data[8];	
	
	Data[0] = VT03_crtl.key>>8;
	Data[1] = VT03_crtl.key&0x00FF;
	Data[2] = VT03_crtl.mode_sw; 
	Data[3] = VT03_crtl.ch_1>>8;
	Data[4] = VT03_crtl.ch_1&0x00FF;
	Data[5] = VT03_crtl.wheel>>8;
	Data[6] = VT03_crtl.wheel&0x00FF;
	Data[7] = VT03_crtl.pause; 

	FDCAN_CLASSIC_TxMessage(&hfdcan3,0x120,8,Data);
}