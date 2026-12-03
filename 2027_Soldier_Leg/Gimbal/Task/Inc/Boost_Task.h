#ifndef __BOOST_TASK_H
#define __BOOST_TASK_H

#include "main.h"

//INCLUDE部分
#include "PID.h"
#include "DT7.h"
#include "VT03.h"
#include "Check_Task.h"
#include "Can_Feedback.h"
#include "Limit_Task.h"
#include "Some_Functions.h"

//摩擦轮转速
#define Friction_Speed        5700

//拨盘转速
#define Dial_Speed            6000

//卡弹检测转速以及电流
#define Jammed_Rpm              15
#define Jammed_Cur           13000

//发射机构状态
typedef enum
{
	Close,
	Open
}Shoot_Condition_t;

typedef struct
{

	bool Single_Flag;    //单发
	bool Fire_Permission; //鼠标左键判断是否开火
	bool Jammed_flag;    //卡弹标志位	
	
}Flag_Bit_t;

typedef struct
{
	bool Q;
	bool B;
	
	uint32_t q_t;
	uint32_t b_t;
}Boost_PC_Ctrl_t;



//摩擦轮加速度计算
typedef struct
{
	uint32_t dwt_l; //计算DT
	uint32_t dwt_r;
	
	float L_Last_Rpm; //上一次转速
	float R_Last_Rpm;
	
	float L_A_Rpm; //转动加速度
	float R_A_Rpm;
}Calculate_Acc;

typedef struct
{
	int16_t L_Rpm; //摩擦轮RPM
	int16_t R_Rpm;
	
	int16_t D_Rpm; //拨盘RPM
	int16_t D_Cur; //拨盘电流
	float D_Pos;   //拨盘位置
	
	float Target_Rpm;   //摩擦轮目标转速
	float D_Target_Rpm; //拨盘目标转速
	float D_Target_Pos; //拨盘目标位置
	
	float L_Motor_Out; //电机输出
	float R_Motor_Out;
	float D_Motor_Out;
	
	uint32_t dwt_dpos;
	
	bool Dial_Status; //拨盘状态(0运行 1就绪)
	bool Dial_Flag;   //单发标志(0未拨弹 1已拨弹)
	Calculate_Acc acc;
}Shoot_Status_t;

void Boost_Init(void);
void Boost_Task(void);
void Boost_Information_Acquisition(Gimbal_Motor_t *gm,Shoot_Status_t *ss);
void Boost_Control_Init(Shoot_Status_t *ss,Shoot_Condition_t *sc,Flag_Bit_t *flag);
void Boost_Rc_Mode(DT7_Ctrl_t *rc_ctrl,VT03_Ctrl_t *vt_ctrl,Shoot_Condition_t *sc,Flag_Bit_t *flag);
void Boost_Pc_Init(Boost_PC_Ctrl_t *pc_ctrl);
void DT7_Pc_Boost(DT7_Ctrl_t *rc_ctrl,Boost_PC_Ctrl_t *pc_ctrl,Shoot_Condition_t *sc,Flag_Bit_t *flag);
void VT03_Pc_Boost(VT03_Ctrl_t *vt_ctrl,Boost_PC_Ctrl_t *pc_ctrl,Shoot_Condition_t *sc,Flag_Bit_t *flag);
void Boost_Control(DT7_Ctrl_t *rc_ctrl,VT03_Ctrl_t *vt_ctrl,Shoot_Status_t *ss,Shoot_Condition_t *sc,Controlled_State_t *cs,Flag_Bit_t *flag);
void Shoot_Control(Heat_Control_t *hc,Shoot_Status_t *ss,Shoot_Condition_t *sc,Flag_Bit_t *flag);
void Boost_Controllor(Shoot_Status_t *ss,Controlled_State_t *cs,Flag_Bit_t *flag);
void Boost_Can_Data_Send(Shoot_Status_t *ss);

//EXTERN部分
extern bool boost_ready_flag;

extern Shoot_Status_t Shoot_Status;
extern Shoot_Condition_t Shoot_Condition;
extern Flag_Bit_t Flag;

#endif
