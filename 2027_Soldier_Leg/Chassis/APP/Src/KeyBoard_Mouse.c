#include "KeyBoard_Mouse.h"
#include "Parameter.h"
#include "Some_Functions.h"

/* 提取自 SOLDIER_LEG_444_1/Chassis/Task/Src/Chassis_Task.c。
 * 保留原按键顺序、500 ms 短按判据及模式互斥逻辑。
 * 不包含串口初始化、任务创建、自救和电机输出。
 */

/* 键鼠模式初始化 */
/* ==================== 第一套：DT7 键鼠 ==================== */
DT7_PC_Ctrl_t DT7_Pc_Ctrl;

void DT7_Pc_Init(DT7_PC_Ctrl_t *DT7_pc_ctrl)
{
	DT7_pc_ctrl->E = 0;
	DT7_pc_ctrl->F = 0;
	DT7_pc_ctrl->R = 0;	
	DT7_pc_ctrl->V = 0;
	DT7_pc_ctrl->SHIFT = 0;
	DT7_pc_ctrl->CTRL = 0;
	
	DT7_pc_ctrl->e_t = 0;
	DT7_pc_ctrl->f_t = 0;
	DT7_pc_ctrl->r_t = 0;
	DT7_pc_ctrl->v_t = 0;
	DT7_pc_ctrl->shift_t = 0;
	DT7_pc_ctrl->ctrl_t = 0;
}

void DT7_Pc_Mode(Flag_Bit_t *flag,
						 DT7_Ctrl_t *DT7_crtl,
						 DT7_PC_Ctrl_t *DT7_pc_ctrl,
						 Goal_Setting_t *goal)
{
	/******R键检测,转换正方向******/

	if((DT7_crtl->key.v&KEY_PRESSED_OFFSET_R) && !DT7_pc_ctrl->R)
	{
		DT7_pc_ctrl->R = 1;
		DT7_pc_ctrl->r_t = HAL_GetTick();
	}
	else if(!(DT7_crtl->key.v&KEY_PRESSED_OFFSET_R) && DT7_pc_ctrl->R)
	{
		DT7_pc_ctrl->R = 0;
		if(HAL_GetTick()-DT7_pc_ctrl->r_t < 500)
		{
			if(!flag->off_flag     			 &&
				 !flag->bump_flag   		   &&
			   !flag->double_bump_flag 	 &&	
				 !flag->jump_flag		 			 &&
	       !flag->spinning_flag   )
			{
				if(flag->change_flag) flag->change_flag = 0;
				else                  flag->change_flag = 1;
			}
			else flag->change_flag = 0;
		}
	}
	
	/******E键检测,小陀螺******/
	if((DT7_crtl->key.v&KEY_PRESSED_OFFSET_E) && !DT7_pc_ctrl->E)
	{
		DT7_pc_ctrl->E = 1;
		DT7_pc_ctrl->e_t = HAL_GetTick();
	}
	else if(!(DT7_crtl->key.v&KEY_PRESSED_OFFSET_E) && DT7_pc_ctrl->E)
	{
		DT7_pc_ctrl->E = 0;
		if(HAL_GetTick()-DT7_pc_ctrl->e_t < 500)
		{
			if(!flag->off_flag  &&
				 !flag->jump_flag &&
				 !flag->bump_flag &&
				 !flag->double_bump_flag  )
			{
				if(flag->spinning_flag) 
				{
					flag->change_flag   = 0;
					flag->spinning_flag = 0;
				}
				else 
				{
					flag->change_flag   = 0;
					flag->spinning_flag = 1;
				}
			}
			else flag->spinning_flag = 0;
		}
	}
	
	/******F键检测,切换腿长******/
	if((DT7_crtl->key.v&KEY_PRESSED_OFFSET_F) && !DT7_pc_ctrl->F)
	{
		DT7_pc_ctrl->F = 1;
		DT7_pc_ctrl->f_t = HAL_GetTick();
	}
	else if(!(DT7_crtl->key.v&KEY_PRESSED_OFFSET_F) && DT7_pc_ctrl->F)
	{
		DT7_pc_ctrl->F = 0;
		if(HAL_GetTick()-DT7_pc_ctrl->f_t < 500)
		{
			if(goal->Target_L0 == DOWN_LEG_LENGTH) goal->Target_L0 = MID_LEG_LENGTH;
			else                                   goal->Target_L0 = DOWN_LEG_LENGTH;
		}
	}
	else
	{
		if(goal->Target_L0!=DOWN_LEG_LENGTH && goal->Target_L0!=MID_LEG_LENGTH && goal->Target_L0!=UP_LEG_LENGTH) //异常腿长目标
		{
			goal->Target_L0 = DOWN_LEG_LENGTH;
		}
	}
	
	/******V键检测,进入磕台阶模式******/
	if((DT7_crtl->key.v&KEY_PRESSED_OFFSET_V) && !DT7_pc_ctrl->V)
	{
		DT7_pc_ctrl->V = 1;
		DT7_pc_ctrl->v_t = HAL_GetTick();
	}
	else if(!(DT7_crtl->key.v&KEY_PRESSED_OFFSET_V) && DT7_pc_ctrl->V)
	{
		DT7_pc_ctrl->V = 0;
		if(HAL_GetTick()-DT7_pc_ctrl->v_t < 500)
		{
			if(!flag->fall_flag     &&  
			   !flag->change_flag   &&
				 !flag->slip_flag[0]  &&
			   !flag->slip_flag[0]  &&
				 !flag->theta_flag[0] &&
				 !flag->theta_flag[1] &&
				 !flag->jump_flag 		&&
	       !flag->spinning_flag &&
				 !flag->double_bump_flag )
			{
				if(!flag->bump_flag) flag->bump_flag = 1;
				else 
				{
					flag->bump_flag = 0;
					goal->Target_L0 = DOWN_LEG_LENGTH;
				}
			}
			else flag->bump_flag = 0;
		}
	}

	/******Ctrl键检测,进入磕二级台阶模式******/
	if((DT7_crtl->key.v&KEY_PRESSED_OFFSET_CTRL) && !DT7_pc_ctrl->CTRL)
	{
		DT7_pc_ctrl->CTRL = 1;
		DT7_pc_ctrl->ctrl_t = HAL_GetTick();
	}
	else if(!(DT7_crtl->key.v&KEY_PRESSED_OFFSET_CTRL) && DT7_pc_ctrl->CTRL)
	{
		DT7_pc_ctrl->CTRL = 0;
		if(HAL_GetTick()-DT7_pc_ctrl->ctrl_t < 500)
		{
			if(!flag->fall_flag     &&  
			   !flag->change_flag   &&
				 !flag->slip_flag[0]  &&
			   !flag->slip_flag[0]  &&
				 !flag->theta_flag[0] &&
				 !flag->theta_flag[1] &&
				 !flag->jump_flag 		&&
	       !flag->spinning_flag &&
				 !flag->bump_flag )
			{
				if(!flag->double_bump_flag) flag->double_bump_flag = 1;
				else 
				{
					flag->double_bump_flag = 0;
					goal->Target_L0 = DOWN_LEG_LENGTH;
				}
			}
			else flag->double_bump_flag = 0;
		}
	}
	
	/******Shift键检测,进入加速模式******/
	if(DT7_crtl->key.v&KEY_PRESSED_OFFSET_SHIFT)
	{
		if(!flag->fall_flag     &&  
			 !flag->change_flag   &&
			 !flag->slip_flag[0]  &&
			 !flag->slip_flag[0]  &&
			 !flag->theta_flag[0] &&
			 !flag->theta_flag[1] &&
			 !flag->jump_flag 		&&
			 !flag->spinning_flag &&
			 !flag->double_bump_flag )		
			{
				flag->shift_flag = 1;
			}
	}
	else
		flag->shift_flag = 0;
		
}

void DT7_Pc_Goal_Site(const DT7_Ctrl_t *DT7_crtl, const Flag_Bit_t *flag,
                  Goal_Setting_t *goal, float follow_theta)
{
    float projected_speed = Max_Output(goal->MAX_Dx * arm_cos_f32(follow_theta), goal->MAX_Dx);

    /* 沿用 444 的按键优先级：小陀螺 A > D > W > S，普通模式 W > S。 */
    if (flag->spinning_flag)
    {
        if      (DT7_crtl->key.v & KEY_PRESSED_OFFSET_A) goal->Pc_X =  projected_speed;
        else if (DT7_crtl->key.v & KEY_PRESSED_OFFSET_D) goal->Pc_X = -projected_speed;
        else if (DT7_crtl->key.v & KEY_PRESSED_OFFSET_W) goal->Pc_X = -projected_speed;
        else if (DT7_crtl->key.v & KEY_PRESSED_OFFSET_S) goal->Pc_X =  projected_speed;
        else                                goal->Pc_X = 0.0f;
    }
    else
    {
        if      (DT7_crtl->key.v & KEY_PRESSED_OFFSET_W) goal->Pc_X =  projected_speed;
        else if (DT7_crtl->key.v & KEY_PRESSED_OFFSET_S) goal->Pc_X = -projected_speed;
        else                                goal->Pc_X = 0.0f;
    }

    /* 沿用 444：小陀螺角速度候选值；是否应用，由外部 spinning_flag 决定。 */
    goal->Pc_Yaw = Max_Output(goal->MAX_Dyaw, goal->MAX_Dyaw);
}

/* ==================== 第二套：VT03 键鼠 =================== */
VT03_PC_Ctrl_t VT03_Pc_Ctrl;

void VT03_Pc_Init(VT03_PC_Ctrl_t *VT03_pc_ctrl)
{
	VT03_pc_ctrl->E = 0;
	VT03_pc_ctrl->F = 0;
	VT03_pc_ctrl->R = 0;	
	VT03_pc_ctrl->V = 0;
	VT03_pc_ctrl->SHIFT = 0;
	VT03_pc_ctrl->CTRL = 0;
	
	VT03_pc_ctrl->e_t = 0;
	VT03_pc_ctrl->f_t = 0;
	VT03_pc_ctrl->r_t = 0;
	VT03_pc_ctrl->v_t = 0;
	VT03_pc_ctrl->shift_t = 0;
	VT03_pc_ctrl->ctrl_t = 0;
}

void VT03_Pc_Mode(Flag_Bit_t *flag,
									const VT03_Ctrl_t *VT03_crtl,
                  VT03_PC_Ctrl_t *VT03_pc_ctrl,
									Goal_Setting_t *goal)
{	
	/******R键检测,转换正方向******/
	if((VT03_crtl->key&KEY_PRESSED_OFFSET_R) && !VT03_pc_ctrl->R)
	{
		VT03_pc_ctrl->R = 1;
		VT03_pc_ctrl->r_t = HAL_GetTick();
	}
	else if(!(VT03_crtl->key&KEY_PRESSED_OFFSET_R) && VT03_pc_ctrl->R)
	{
		VT03_pc_ctrl->R = 0;
		if(HAL_GetTick()-VT03_pc_ctrl->r_t < 500)
		{
			if(!flag->off_flag     		  &&
				 !flag->bump_flag    	  	&&
				 !flag->double_bump_flag	&&
	       !flag->spinning_flag   )
			{
				if(flag->change_flag) flag->change_flag = 0;
				else                  flag->change_flag = 1;
			}
			else flag->change_flag = 0;
		}
	}
	
	/******E键检测,小陀螺******/
	if((VT03_crtl->key&KEY_PRESSED_OFFSET_E) && !VT03_pc_ctrl->E)
	{
		VT03_pc_ctrl->E = 1;
		VT03_pc_ctrl->e_t = HAL_GetTick();
	}
	else if(!(VT03_crtl->key&KEY_PRESSED_OFFSET_E) && VT03_pc_ctrl->E)
	{
		VT03_pc_ctrl->E = 0;
		if(HAL_GetTick()-VT03_pc_ctrl->e_t < 500)
		{
			if(!flag->off_flag  &&
				 !flag->bump_flag &&
				 !flag->double_bump_flag  )
			{
				if(flag->spinning_flag) 
				{
					flag->change_flag   = 0;
					flag->spinning_flag = 0;
				}
				else 
				{
					flag->change_flag   = 0;
					flag->spinning_flag = 1;
				}
			}
			else flag->spinning_flag = 0;
		}
	}
	
	/******F键检测,切换腿长******/
	if((VT03_crtl->key&KEY_PRESSED_OFFSET_F) && !VT03_pc_ctrl->F)
	{
		VT03_pc_ctrl->F = 1;
		VT03_pc_ctrl->f_t = HAL_GetTick();
	}
	else if(!(VT03_crtl->key&KEY_PRESSED_OFFSET_F) && VT03_pc_ctrl->F)
	{
		VT03_pc_ctrl->F = 0;
		if(HAL_GetTick()-VT03_pc_ctrl->f_t < 500)
		{
			if(goal->Target_L0 == DOWN_LEG_LENGTH) goal->Target_L0 = MID_LEG_LENGTH;
			else                                   goal->Target_L0 = DOWN_LEG_LENGTH;
		}
	}
	else
	{
		if(goal->Target_L0!=DOWN_LEG_LENGTH && goal->Target_L0!=MID_LEG_LENGTH && goal->Target_L0!=UP_LEG_LENGTH) //异常腿长目标
		{
			goal->Target_L0 = DOWN_LEG_LENGTH;
		}
	}
	
	/******V键检测,进入磕台阶模式******/
	if((VT03_crtl->key&KEY_PRESSED_OFFSET_V) && !VT03_pc_ctrl->V)
	{
		VT03_pc_ctrl->V = 1;
		VT03_pc_ctrl->v_t = HAL_GetTick();
	}
	else if(!(VT03_crtl->key&KEY_PRESSED_OFFSET_V) && VT03_pc_ctrl->V)
	{
		VT03_pc_ctrl->V = 0;
		if(HAL_GetTick()-VT03_pc_ctrl->v_t < 500)
		{
			if(!flag->fall_flag     &&  
			   !flag->change_flag   &&
				 !flag->slip_flag[0]  &&
			   !flag->slip_flag[0]  &&
				 !flag->theta_flag[0] &&
				 !flag->theta_flag[1] &&
	       !flag->spinning_flag &&
				 !flag->double_bump_flag  )
			{
				if(!flag->bump_flag) flag->bump_flag = 1;
				else 
				{
					flag->bump_flag = 0;
					goal->Target_L0 = DOWN_LEG_LENGTH;
				}
			}
			else flag->bump_flag = 0;
		}
	}
	/******Ctrl键检测,进入磕二级台阶模式******/
	if((VT03_crtl->key&KEY_PRESSED_OFFSET_CTRL) && !VT03_pc_ctrl->CTRL)
	{
		VT03_pc_ctrl->CTRL = 1;
		VT03_pc_ctrl->ctrl_t = HAL_GetTick();
	}
	else if(!(VT03_crtl->key&KEY_PRESSED_OFFSET_CTRL) && VT03_pc_ctrl->CTRL)
	{
		VT03_pc_ctrl->CTRL = 0;
		if(HAL_GetTick()-VT03_pc_ctrl->ctrl_t < 500)
		{
			if(!flag->fall_flag     &&  
			   !flag->change_flag   &&
				 !flag->slip_flag[0]  &&
			   !flag->slip_flag[0]  &&
				 !flag->theta_flag[0] &&
				 !flag->theta_flag[1] &&
				 !flag->jump_flag 		&&
	       !flag->spinning_flag &&
				 !flag->bump_flag )
			{
				if(!flag->double_bump_flag) flag->double_bump_flag = 1;
				else 
				{
					flag->double_bump_flag = 0;
					goal->Target_L0 = DOWN_LEG_LENGTH;
				}
			}
			else flag->double_bump_flag = 0;
		}
	}
	
	/******Shift键检测,进入加速模式******/
	if(VT03_crtl->key&KEY_PRESSED_OFFSET_SHIFT)
	{
		if(!flag->fall_flag     &&  
			 !flag->change_flag   &&
			 !flag->slip_flag[0]  &&
			 !flag->slip_flag[0]  &&
			 !flag->theta_flag[0] &&
			 !flag->theta_flag[1] &&
			 !flag->jump_flag 		&&
			 !flag->spinning_flag &&
			 !flag->double_bump_flag )		
			{
				flag->shift_flag = 1;
			}
	}
	else
		flag->shift_flag = 0;	
	
}

void VT03_Pc_Goal_Site(const VT03_Ctrl_t *VT03_crtl, const Flag_Bit_t *flag,
                  Goal_Setting_t *goal, float follow_theta)
{
    float projected_speed = Max_Output(goal->MAX_Dx * arm_cos_f32(follow_theta), goal->MAX_Dx);

    /* 沿用 444 的按键优先级：小陀螺 A > D > W > S，普通模式 W > S。 */
    if (flag->spinning_flag)
    {
        if      (VT03_crtl->key & KEY_PRESSED_OFFSET_A) goal->Pc_X =  projected_speed;
        else if (VT03_crtl->key & KEY_PRESSED_OFFSET_D) goal->Pc_X = -projected_speed;
        else if (VT03_crtl->key & KEY_PRESSED_OFFSET_W) goal->Pc_X = -projected_speed;
        else if (VT03_crtl->key & KEY_PRESSED_OFFSET_S) goal->Pc_X =  projected_speed;
        else                                goal->Pc_X = 0.0f;
    }
    else
    {
        if      (VT03_crtl->key & KEY_PRESSED_OFFSET_W) goal->Pc_X =  projected_speed;
        else if (VT03_crtl->key & KEY_PRESSED_OFFSET_S) goal->Pc_X = -projected_speed;
        else                                goal->Pc_X = 0.0f;
    }

    /* 沿用 444：小陀螺角速度候选值；是否应用，由外部 spinning_flag 决定。 */
    goal->Pc_Yaw = Max_Output(goal->MAX_Dyaw, goal->MAX_Dyaw);
}
