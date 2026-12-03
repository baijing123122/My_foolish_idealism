#ifndef __GIMBAL_TASK_H
#define __GIMBAL_TASK_H

#include "main.h"

//INCLUDE部分
#include "PID.h"
#include "VT03.h"
#include "DT7.h"
#include "Aim_Task.h"
#include "Ins_Task.h"
#include "Check_Task.h"
#include "Can_Feedback.h"
#include "Some_Functions.h"

//角度转弧度
#define Ang_PI 0.01745329f
//弧度转角度
#define PI_Ang 57.2957805f

//正负方向零点位置
#define ZERO_HEAD_YAW   -1.50885439f 	//正方向零点位置
#define ZERO_BACK_YAW    1.58326149f 	//负方向零点位置
#define ZERO_RIGHT_YAW  -0.00306844711f	//右方向零点位置
#define ZERO_LEFT_YAW    -3.10822463f		//左方向零点位置

//云台俯仰角限位
#define PITCH_UP_LIMIT_POSITION     30
#define PITCH_DOWN_LIMIT_POSITION  -21

//控制器灵敏度以及死区设置
#define RC_PITCH_SENSITIVITY        0.0004
#define RC_YAW_SENSITIVITY          0.0006
#define RC_DEADBAND                 5

#define PC_PITCH_SENSITIVITY        0.0008
#define PC_YAW_SENSITIVITY          0.0008
#define PC_DEADBAND                 10

//自救有关结构体，
typedef struct
{
	bool run_flag;         //启动标志
	float Yaw_Zero_Target; //零点目标位置
}Self_Rescue_t;



typedef struct 
{
	int16_t Rc_Pitch; //遥控器数据
	int16_t Rc_Yaw;
	int16_t Pc_Pitch;
	int16_t Pc_Yaw;
	
	float abs_yaw;   //绝对数据
	
	float yaw;       //陀螺仪数据
	float d_yaw;
	float pitch; 
	float d_pitch;
	
	float abs_yaw_ref; //绝对控制下的目标值
	
	float yaw_ref;  //相对控制下的目标值
	float pitch_ref; 
	
	float Yaw_Motor_Out;   //电机输出
	float Pitch_Motor_Out; 
}Gimbal_Status_t;

void Gimbal_Init(void);
void Gimbal_Task(void);
void Auto_Aim(Aim_Rx *aim,Gimbal_Status_t *gs);
void Gimbal_Target_Limit(Gimbal_Status_t *gs);
void Gimbal_Can_Data_Send(Gimbal_Status_t *gs);
void Variable_Information_Acquisition(INS_t *ins,Gimbal_Motor_t *gm,Gimbal_Status_t *gs);
void Gimbal_Controllor(Gimbal_Status_t *gs,Self_Rescue_t *self_re,Controlled_State_t *cs);
void Gimbal_Control(DT7_Ctrl_t *dt7_ctrl,VT03_Ctrl_t *vt03_ctrl,Gimbal_Status_t *gs,Self_Rescue_t *self_re,Controlled_State_t *cs);

//EXTERN部分
extern bool gimbal_ready_flag;

extern Gimbal_Status_t Gimbal_Status;
extern bool Aim_Permission; 
extern bool break_chassis_flag;

extern PID_t Auto_Yaw_P_Pid;

#endif
