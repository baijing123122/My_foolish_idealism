#include "Boost_Task.h"

//全局变量定义部分
Shoot_Status_t Shoot_Status;
Shoot_Condition_t Shoot_Condition;
Boost_PC_Ctrl_t DT7_Boost_Pc_Ctrl;
Boost_PC_Ctrl_t VT03_Boost_Pc_Ctrl;

//建立控制器结构体
PID_t L_Rpm_Pid; //摩擦轮
PID_t R_Rpm_Pid;
PID_t L_Torque_Pid;
PID_t R_Torque_Pid;
PID_t D_Rpm_Pid; //拨盘
PID_t D_Pos_Pid;

//建立前馈控制结构体
Feedforward_t Shoot_FD[2]; //摩擦轮(0为左 1为右)

Flag_Bit_t Flag;

bool boost_ready_flag; //当前线程初始化完成标志

/*******************************************************************************************************
Boost任务初始化
********************************************************************************************************/
void Boost_Init(void)
{
	//初始化PID
	PID_Init(&L_Rpm_Pid   ,  6000.0f,1000.0f,0,    8.0f,     0.0f,      0.0f,0,0,0,0, 0,NO_CIRCLE,NONE);
	PID_Init(&R_Rpm_Pid   ,  6000.0f,1000.0f,0,    8.0f,     0.0f,      0.0f,0,0,0,0, 0,NO_CIRCLE,NONE);
	PID_Init(&L_Torque_Pid, 16000.0f,3000.0f,0,    2.0f,     0.0f,      0.0f,0,0,0,0,10,NO_CIRCLE,NONE);
	PID_Init(&R_Torque_Pid, 16000.0f,3000.0f,0,    2.0f,     0.0f,      0.0f,0,0,0,0,10,NO_CIRCLE,NONE);
	PID_Init(&D_Pos_Pid  , 16000.0f,9000.0f,0, 8000.0f,     0.0f,    800.0f,0,0,0,0, 0,RADIAN,NONE);
	PID_Init(&D_Rpm_Pid  , 16000.0f,3000.0f,0,    8.0f,     0.0f,      0.0f,0,0,0,0,10,NO_CIRCLE,NONE);
	
	//初始化前馈函数(c0=静态增益 c1=速度补偿 c2=加速度补偿)
	static float ffc_c_L[3] = {0.00012, 0.00000000004, 0.000000000001};
	static float ffc_c_R[3] = {0.00012, 0.00000000004, 0.000000000001};
	Feedforward_Init(&Shoot_FD[0],0.30,ffc_c_L,0.05,1,1);
	Feedforward_Init(&Shoot_FD[1],0.30,ffc_c_R,0.05,1,1);
	
	//控制状态初始化
	Boost_Control_Init(&Shoot_Status,&Shoot_Condition,&Flag);
	Boost_Pc_Init(&DT7_Boost_Pc_Ctrl);
	Boost_Pc_Init(&VT03_Boost_Pc_Ctrl);
	Flag.Single_Flag = 0;
	
	//初始化完成
	boost_ready_flag = 1;
	Limit_Init();
	
	//等待
	while(!all_ready_flag) {osDelay(1);}
}

/*******************************************************************************************************
Boost任务
********************************************************************************************************/
void Boost_Task(void)
{
	Boost_Information_Acquisition(&Gimbal_Motor,&Shoot_Status);
	Boost_Control(&DT7_crtl,&VT03_crtl,&Shoot_Status,&Shoot_Condition,&Controlled_State,&Flag);
	Shoot_Control(&Heat_Control,&Shoot_Status,&Shoot_Condition,&Flag);
	Boost_Controllor(&Shoot_Status,&Controlled_State,&Flag);
	Boost_Can_Data_Send(&Shoot_Status);
}

/*******************************************************************************************************
发射机构关键数据获取
********************************************************************************************************/
void Boost_Information_Acquisition(Gimbal_Motor_t *gm,
									  Shoot_Status_t *ss)
{
	//获取摩擦轮RPM
	ss->L_Rpm = gm->Dji_3508[1].speed_rpm;
	ss->R_Rpm = gm->Dji_3508[2].speed_rpm;
	
	//获取拨盘RPM以及电流
	ss->D_Rpm = gm->Dji_3508[0].speed_rpm;
	ss->D_Cur = gm->Dji_3508[0].given_current;
	
	//估算拨盘位置
	ss->D_Pos = Half_Circle_RADIAN(ss->D_Pos + ((Limit_Min(ss->D_Rpm,20)/19.0f/2.5f)/60.0f)*2.0f*PI*DWT_GetDeltaT(&ss->dwt_dpos));
	
	//计算摩擦轮转动加速度
	ss->acc.L_A_Rpm = ((ss->L_Rpm - ss->acc.L_Last_Rpm)*((2.0f*PI)/60.0f))/DWT_GetDeltaT(&ss->acc.dwt_l);
	ss->acc.R_A_Rpm = ((ss->R_Rpm - ss->acc.R_Last_Rpm)*((2.0f*PI)/60.0f))/DWT_GetDeltaT(&ss->acc.dwt_r);
	ss->acc.L_Last_Rpm = ss->L_Rpm;
	ss->acc.R_Last_Rpm = ss->R_Rpm;
}

/*******************************************************************************************************
发射机构控制状态初始化
********************************************************************************************************/
void Boost_Control_Init(Shoot_Status_t *ss,
												Shoot_Condition_t *sc,Flag_Bit_t *flag)
{
	*sc = Close;
	flag->Fire_Permission = 0;
	flag->Jammed_flag = 0;
	
	ss->Target_Rpm = 0;
	ss->D_Target_Rpm = 0;
	ss->D_Target_Pos = ss->D_Pos;
	ss->Dial_Status = 0;
	ss->Dial_Flag = 0;
}

/*******************************************************************************************************
发射机构遥控器模式
********************************************************************************************************/
void Boost_Rc_Mode(DT7_Ctrl_t *rc_ctrl,
				   VT03_Ctrl_t *vt_ctrl,
				   Shoot_Condition_t *sc,Flag_Bit_t *flag)
{
	*sc = Close;
	flag->Fire_Permission = 0;
	
	if(Remote_Select == DT7)
	{
		if(switch_is_up(rc_ctrl->rc.s[1]))
		{
			*sc = Open;
			if(rc_ctrl->rc.ch[0] == 660) flag->Fire_Permission = 1;
		}
	}
	else if(Remote_Select == VT_03)
	{
		flag->Single_Flag = 0; //扳机按住连发，松开停拨
		
		if(vt_ctrl->fn_1 == 1) //开启摩擦轮
		{
			*sc = Open;
			if(vt_ctrl->trigger == 1) flag->Fire_Permission = 1;
		}
	}
}

/*******************************************************************************************************
发射机构控制逻辑
********************************************************************************************************/
void Boost_Control(DT7_Ctrl_t *rc_ctrl,
				   VT03_Ctrl_t *vt_ctrl,
				   Shoot_Status_t *ss,
				   Shoot_Condition_t *sc,
				   Controlled_State_t *cs,Flag_Bit_t *flag)
{
	static Remote_Select_t last_remote = UNLINK;
	static Controlled_State_t last_state = ERO;
	
	//切换遥控器或控制模式时复位
	if(last_remote != Remote_Select || last_state != *cs)
	{
		Boost_Control_Init(ss,sc,flag);
		Boost_Pc_Init(&DT7_Boost_Pc_Ctrl);
		Boost_Pc_Init(&VT03_Boost_Pc_Ctrl);
		last_remote = Remote_Select;
		last_state = *cs;
	}
	
	if((*cs == RC || *cs == MOUSE) &&
	   (Remote_Select == DT7 || Remote_Select == VT_03) && !Down_Cboard_Info.fall_flag)
	{
		if(*cs == RC) //遥控器模式
		{
			Boost_Rc_Mode(rc_ctrl,vt_ctrl,sc,flag);
		}
		else if(*cs == MOUSE) //键鼠模式
		{
			if(Remote_Select == DT7)
			{
				DT7_Pc_Boost(rc_ctrl,&DT7_Boost_Pc_Ctrl,sc,flag);
			}
			else if(Remote_Select == VT_03)
			{
				VT03_Pc_Boost(vt_ctrl,&VT03_Boost_Pc_Ctrl,sc,flag);
			}
		}
	}
	else //停机、失联或倒地
	{
		Boost_Control_Init(ss,sc,flag);
		Boost_Pc_Init(&DT7_Boost_Pc_Ctrl);
		Boost_Pc_Init(&VT03_Boost_Pc_Ctrl);
	}
}

/*******************************************************************************************************
拨盘目标控制
********************************************************************************************************/
void Shoot_Control(Heat_Control_t *hc,
				   Shoot_Status_t *ss,
				   Shoot_Condition_t *sc,Flag_Bit_t *flag)
{
	static int back_time = 0;       //反拨时间
	static int redu_bullet_num = 1; //热量冗余弹丸
	
	if(*sc == Close) //关闭
	{
		ss->Dial_Status = 0;
		ss->Dial_Flag = 0;
		ss->Target_Rpm = 0;
		ss->D_Target_Rpm = 0;
		ss->D_Target_Pos = ss->D_Pos;
		flag->Jammed_flag = 0;
		back_time = 0;
	}
	else if(*sc == Open) //开启摩擦轮
	{
		ss->Target_Rpm = Friction_Speed;
		if(!flag->Fire_Permission) ss->Dial_Flag = 0;
		
		if(!flag->Single_Flag) //连发
		{
			ss->D_Target_Pos = ss->D_Pos;
			
			if(flag->Fire_Permission)
			{
				if(abs(ss->D_Cur)>=Jammed_Cur && abs(ss->D_Rpm)<=Jammed_Rpm)
					flag->Jammed_flag = 1;
				
				if(flag->Jammed_flag) //卡弹反拨
				{
					back_time++;
					ss->D_Target_Rpm = -300;
					if(back_time>=160)
					{
						back_time = 0;
						flag->Jammed_flag = 0;
					}
				}
				else //根据剩余热量设置转速
				{
					if(hc->bullet_num>=10)
					{
						ss->D_Target_Rpm = Dial_Speed;
					}
					else
					{
						ss->D_Target_Rpm = Dial_Speed*((float)(hc->bullet_num - redu_bullet_num)/9.0f);
						if(ss->D_Target_Rpm<=0) ss->D_Target_Rpm = 0;
					}
				}
			}
			else ss->D_Target_Rpm = 0;
		}
		else //单发
		{
			if(flag->Fire_Permission && !ss->Dial_Flag)
			{
				if(abs(ss->D_Cur)>=Jammed_Cur && abs(ss->D_Rpm)<=Jammed_Rpm)
					flag->Jammed_flag = 1;
				
				if(flag->Jammed_flag) //卡弹反拨
				{
					back_time++;
					ss->D_Target_Pos = Half_Circle_RADIAN(ss->D_Target_Pos - PI/4.0f);
					if(back_time>=160)
					{
						back_time = 0;
						flag->Jammed_flag = 0;
					}
				}
				else //拨一发
				{
					ss->D_Target_Pos = Half_Circle_RADIAN(ss->D_Target_Pos + PI/5.0f);
					ss->Dial_Flag = 1;
				}
			}
		}
	}
}

/*******************************************************************************************************
发射机构控制器
********************************************************************************************************/
void Boost_Controllor(Shoot_Status_t *ss,
											Controlled_State_t *cs,Flag_Bit_t *flag)
{
	//摩擦轮前馈计算
	Feedforward_Calculate(&Shoot_FD[0],ss->acc.L_A_Rpm);
	Feedforward_Calculate(&Shoot_FD[1],ss->acc.R_A_Rpm);
	
	if((*cs == RC || *cs == MOUSE) &&
	   (Remote_Select == DT7 || Remote_Select == VT_03) && !Down_Cboard_Info.fall_flag)
	{
		ss->L_Motor_Out = PID_Calculate(&L_Rpm_Pid,ss->L_Rpm, ss->Target_Rpm)
						- (10.0f/3.0f)*(3591.0f/187.0f)*(16384.0f/20.0f)*Shoot_FD[0].Output;
		ss->R_Motor_Out = PID_Calculate(&R_Rpm_Pid,ss->R_Rpm,-ss->Target_Rpm)
						- (10.0f/3.0f)*(3591.0f/187.0f)*(16384.0f/20.0f)*Shoot_FD[1].Output;
		
		if(!flag->Single_Flag)
		{
			ss->D_Motor_Out = PID_Calculate(&D_Rpm_Pid,ss->D_Rpm,ss->D_Target_Rpm);
		}
		else
		{
			ss->D_Motor_Out = PID_Calculate(&D_Pos_Pid,ss->D_Pos,ss->D_Target_Pos);
		}
	}
	else
	{
		ss->L_Motor_Out = 0;
		ss->R_Motor_Out = 0;
		ss->D_Motor_Out = 0;
	}
}

/*******************************************************************************************************
向发射机构电机发送消息
********************************************************************************************************/
void Boost_Can_Data_Send(Shoot_Status_t *ss)
{
	Dji_Motor_Ctrl(&hfdcan2,0x200,Max_Output(ss->D_Motor_Out,16384),Max_Output(ss->L_Motor_Out,16384),Max_Output(ss->R_Motor_Out,16384),0);
}
