#include "Gimbal_Task.h"
#include "KeyBoard_Mouse.h"

//全局变量定义部分
Self_Rescue_t Self_Rescue; //自救
Gimbal_Status_t Gimbal_Status; 

//建立控制器结构体
PID_t Yaw_P_Pid; //云台
PID_t Yaw_S_Pid;
PID_t Pitch_P_Pid; 
PID_t Pitch_S_Pid; 

PID_t Auto_Yaw_P_Pid; //自瞄云台
PID_t Auto_Yaw_S_Pid;
PID_t Auto_Pitch_P_Pid; 
PID_t Auto_Pitch_S_Pid; 

PID_t Abs_Yaw_P_Pid;

//建立前馈控制结构体
Feedforward_t Dyaw_FD;		 //YAW轴

bool Aim_Permission = 0;  //自瞄许可
bool break_chassis_flag = 0;  //底盘断电标志位

bool gimbal_ready_flag; //当前线程初始化完成标志 

/*******************************************************************************************************
Gimbal任务初始化
********************************************************************************************************/
void Gimbal_Init(void)
{
	//初始化PID
	PID_Init(&Pitch_P_Pid,    35,  	 15, 	0,    70,     0,     2,  0,0,0,0, 0,RADIAN,NONE); //云台
	PID_Init(&Pitch_S_Pid, 16384,  1000, 	0,  2000,     0,     0,  0,0,0,0, 0,NO_CIRCLE,NONE);          
	PID_Init(&Yaw_P_Pid,   	  35, 	 10,  0, 	  75,     0, 	   5,  0,0,0,0, 0,RADIAN,NONE);             
	PID_Init(&Yaw_S_Pid,    16384, 4000,  0,  2100,     0,     0,  0,0,0,0, 0,NO_CIRCLE,NONE);          

	PID_Init(&Auto_Pitch_P_Pid,  		  60,  	 15, 	0,   150,     0,    4,  0,0,0,0, 4,RADIAN,NONE); //云台   //300
	PID_Init(&Auto_Pitch_S_Pid, 	 16384,  0.15, 	0,   4000,   0.0,   0,  0,0,0,0, 0,NO_CIRCLE,NONE);          
	PID_Init(&Auto_Yaw_P_Pid,  	  	60,     0,  0,     100,     0,    4,  0,0,0,0, 0,RADIAN,NONE);          //75   
	PID_Init(&Auto_Yaw_S_Pid,  		 16384,   400,  0,   4000,   0.0,   0,  0,0,0,0, 0,NO_CIRCLE,NONE);          

	PID_Init(&Abs_Yaw_P_Pid , 10000, 5000, 0,  8000,     0,  900,  0,0,0,0, 0,RADIAN,NONE);
	
	//初始化前馈函数(c0=静态增益 c1=速度补偿 c2=加速度补偿)
	static float ffc_c_dyaw[3] = {  255, 0.00000000001, 0.000000000001}; //YAW轴
	
	Feedforward_Init(&Dyaw_FD ,16384,ffc_c_dyaw,0.05,1,1); //YAW轴
		
	//初始化完成
	gimbal_ready_flag  = 1;
	
	//等待
	while(!all_ready_flag) {osDelay(1);}
}

/*******************************************************************************************************
Gimbal任务
********************************************************************************************************/
void Gimbal_Task(void)
{
	Variable_Information_Acquisition(&INS,&Gimbal_Motor,&Gimbal_Status);
	Gimbal_Control(&DT7_crtl,&VT03_crtl,&Gimbal_Status,&Self_Rescue,&Controlled_State);
	Auto_Aim(&aim_rx,&Gimbal_Status);
	Gimbal_Target_Limit(&Gimbal_Status);
	Gimbal_Controllor(&Gimbal_Status,&Self_Rescue,&Controlled_State);
	Gimbal_Can_Data_Send(&Gimbal_Status);
}

/*******************************************************************************************************
云台关键数据获取
********************************************************************************************************/
void Variable_Information_Acquisition(INS_t *ins,
                                      Gimbal_Motor_t *gm,
                                      Gimbal_Status_t *gs)
{//计算获取云台电机绝对位置
	gs->abs_yaw = Half_Circle_RADIAN((gm->Dji_6020[0].ecd/8191.0f)*2*PI);
	
	//计算获取云台陀螺仪数据
	gs->yaw     = ins->Yaw;
	gs->d_yaw   = ins->Gyro[2];
	gs->pitch   = ins->Roll;
	gs->d_pitch = ins->Gyro[1];
}

/*******************************************************************************************************
云台控制各项参数初始化
********************************************************************************************************/
static void Gimbal_Control_Init(Gimbal_Status_t *gs)
{ 
	
	gs->yaw_ref   = gs->yaw; //云台目标重置
	gs->pitch_ref = gs->pitch;
    gs->Rc_Pitch = 0;
    gs->Rc_Yaw = 0;
    gs->Pc_Pitch = 0;
    gs->Pc_Yaw = 0;
	
	Aim_Permission  = 0; //许可重置
}

/*******************************************************************************************************
遥控器模式
********************************************************************************************************/
void Gimbal_Rc_Mode(DT7_Ctrl_t *dt7_ctrl ,VT03_Ctrl_t *vt03_ctrl)
{
    Aim_Permission = 0;
    if(Remote_Select == DT7)
        Aim_Permission = (dt7_ctrl->rc.ch[1] == 660);
		else if (Remote_Select == VT_03)
				Aim_Permission = vt03_ctrl->fn_2;
}

static void Gimbal_Pc_Reset(void)
{
    // 两套键鼠状态分别复位，避免切换模式后处理上次遗留的松键事件。
    DT7_Pc_Init_Gimbal(&DT7_Pc_Ctrl);
    VT03_Pc_Init_Gimbal(&VT03_Pc_Ctrl);
}



/*******************************************************************************************************
寻找合适的YAW轴复位零点
********************************************************************************************************/
void Chose_Zero_Target(Gimbal_Status_t *gs,
											 Self_Rescue_t *self_re)
{
	static float dis_to_head = 0; //到正方向零点位置最小角度值
	static float dis_to_back = 0; //到负方向零点位置最小角度值
	
	dis_to_head = fabs(Find_Min_RADIAN(gs->abs_yaw,ZERO_HEAD_YAW));
	dis_to_back = fabs(Find_Min_RADIAN(gs->abs_yaw,ZERO_BACK_YAW));
	
	if(dis_to_head <= dis_to_back) self_re->Yaw_Zero_Target = ZERO_HEAD_YAW;
	else                           self_re->Yaw_Zero_Target = ZERO_BACK_YAW;
	
	gs->abs_yaw_ref = self_re->Yaw_Zero_Target; //对绝对位置目标进行赋值
}

/*******************************************************************************************************
云台控制逻辑
********************************************************************************************************/
void Gimbal_Control(DT7_Ctrl_t *dt7_ctrl,
                    VT03_Ctrl_t *vt03_ctrl,
                    Gimbal_Status_t *gs,
                    Self_Rescue_t *self_re,
                    Controlled_State_t *cs)
{
    static Remote_Select_t last_remote = UNLINK;
    static Controlled_State_t last_state = ERO;
    Remote_Select_t remote = Remote_Select;
    Controlled_State_t state = *cs;

    // 输入源或控制模式变化时，复位云台目标、自瞄许可和 C 键边沿状态。
    if(remote != last_remote || state != last_state)
    {
        Gimbal_Control_Init(gs);
        Gimbal_Pc_Reset();
        last_remote = remote;
        last_state = state;
    }
							
    // 停机、失联或无效模式统一退出，不沿用旧输入和旧许可。
    if((state != RC && state != MOUSE) || (remote != DT7 && remote != VT_03))
    {
        break_chassis_flag = 0;
        self_re->run_flag = 0;
        gs->abs_yaw_ref = gs->abs_yaw;
        Gimbal_Control_Init(gs);
        Gimbal_Pc_Reset();
        return;
    }

    if(Down_Cboard_Info.fall_flag)
    {
        // 保留原自救触发方式和已选定的绝对角目标。
        if(!self_re->run_flag &&
           ((remote == DT7 && ((dt7_ctrl->key.v & KEY_PRESSED_OFFSET_R) || dt7_ctrl->rc.ch[0] == -660)) ||
            (remote == VT_03 && ((vt03_ctrl->key & KEY_PRESSED_OFFSET_R) || ((int16_t)vt03_ctrl->ch_0 - 1024) == -660))))
        {
            Chose_Zero_Target(gs, self_re);
            self_re->run_flag = 1;
        }
        Gimbal_Control_Init(gs);
        Gimbal_Pc_Reset();
        return;
    }

    self_re->run_flag = 0;

    if(state == RC)
    {
        if(remote == DT7)
        {
            gs->Rc_Pitch = Limit_Min(dt7_ctrl->rc.ch[3], RC_DEADBAND);
            gs->Rc_Yaw = Limit_Min(dt7_ctrl->rc.ch[2], RC_DEADBAND);
            gs->yaw_ref = Half_Circle_ANGLE(gs->yaw_ref - RC_YAW_SENSITIVITY * gs->Rc_Yaw);
            gs->pitch_ref += RC_PITCH_SENSITIVITY * gs->Rc_Pitch;
            Gimbal_Rc_Mode(dt7_ctrl, vt03_ctrl);
        }
        else if (remote == VT_03)
        {
            gs->Rc_Pitch = Limit_Min((int16_t)vt03_ctrl->ch_3 - 1024, RC_DEADBAND);
            gs->Rc_Yaw = Limit_Min((int16_t)vt03_ctrl->ch_2 - 1024, RC_DEADBAND);
            gs->yaw_ref = Half_Circle_ANGLE(gs->yaw_ref - RC_YAW_SENSITIVITY * gs->Rc_Yaw);
            gs->pitch_ref += RC_PITCH_SENSITIVITY * gs->Rc_Pitch;
            Gimbal_Rc_Mode(dt7_ctrl,vt03_ctrl);

        }
    }
    else if(remote == DT7)
    {
        DT7_Pc_Goal_Site(dt7_ctrl, gs);
        DT7_Pc_Gimbal(dt7_ctrl, &DT7_Pc_Ctrl);
    }
    else
    {
        VT03_Pc_Goal_Site(vt03_ctrl, gs);
        VT03_Pc_Gimbal(vt03_ctrl, &VT03_Pc_Ctrl);
    }
}

/*******************************************************************************************************
自瞄控制逻辑
********************************************************************************************************/
void Auto_Aim(Aim_Rx *aim,
							Gimbal_Status_t *gs)
{
	if(Aim_Permission && aim->mode != 0)
	{
		gs->yaw_ref = aim->yaw*PI_Ang;
		gs->pitch_ref = -aim->pitch*PI_Ang;
	}
}

/*******************************************************************************************************
对目标值进行限制
********************************************************************************************************/
void Gimbal_Target_Limit(Gimbal_Status_t *gs)
{
	if		 (gs->pitch_ref > PITCH_UP_LIMIT_POSITION  ) gs->pitch_ref = PITCH_UP_LIMIT_POSITION;
	else if  (gs->pitch_ref < PITCH_DOWN_LIMIT_POSITION) gs->pitch_ref = PITCH_DOWN_LIMIT_POSITION;
}

/*******************************************************************************************************
云台控制器
********************************************************************************************************/
void Gimbal_Controllor(Gimbal_Status_t *gs,
                       Self_Rescue_t *self_re,
                       Controlled_State_t *cs)
{
	//云台前馈计算
	//YAW前馈计算
	Feedforward_Calculate(&Dyaw_FD,Down_Cboard_Info.down_dyaw + gs->d_yaw);
	
	if((*cs == RC || *cs == MOUSE) && (Remote_Select == DT7 || Remote_Select == VT_03))
	{
		if(Down_Cboard_Info.fall_flag) //倒地
		{
			gs->Yaw_Motor_Out   = 0; //云台
			gs->Pitch_Motor_Out = 0;
			
			if(self_re->run_flag) //启动 云台复位
			{
				gs->Yaw_Motor_Out = -PID_Calculate(&Abs_Yaw_P_Pid,gs->abs_yaw,gs->abs_yaw_ref);
			}
		}
		else //正常
		{

			if(Aim_Permission && aim_rx.mode != 0)
			{
				PID_Calculate(&Auto_Yaw_P_Pid  ,gs->yaw*Ang_PI  ,gs->yaw_ref*Ang_PI  ); //云台
				PID_Calculate(&Auto_Pitch_P_Pid,gs->pitch*Ang_PI,gs->pitch_ref*Ang_PI);  
				gs->Yaw_Motor_Out   = PID_Calculate(&Auto_Yaw_S_Pid  ,gs->d_yaw  ,Auto_Yaw_P_Pid.Output  ) - Dyaw_FD.Output;
				gs->Pitch_Motor_Out = PID_Calculate(&Auto_Pitch_S_Pid,gs->d_pitch,Auto_Pitch_P_Pid.Output);
			}
			else
			{
				PID_Calculate(&Yaw_P_Pid  ,gs->yaw*Ang_PI  ,gs->yaw_ref*Ang_PI  ); //云台
				PID_Calculate(&Pitch_P_Pid,gs->pitch*Ang_PI,gs->pitch_ref*Ang_PI);  
				gs->Yaw_Motor_Out   = PID_Calculate(&Yaw_S_Pid  ,gs->d_yaw  ,Yaw_P_Pid.Output  ) - Dyaw_FD.Output;
				gs->Pitch_Motor_Out = PID_Calculate(&Pitch_S_Pid,gs->d_pitch,Pitch_P_Pid.Output);
			}
			
			
		}
	}
	else
	{
		//云台
		gs->Pitch_Motor_Out = 0;
		gs->Yaw_Motor_Out   = 0;
	}
}

/*******************************************************************************************************
向电机发送消息
********************************************************************************************************/
void Gimbal_Can_Data_Send(Gimbal_Status_t *gs)
{
	Dji_Motor_Ctrl(&hfdcan1,0x1FE,-Max_Output(gs->Yaw_Motor_Out,16384),0,Max_Output(gs->Pitch_Motor_Out,16384),0);

}


