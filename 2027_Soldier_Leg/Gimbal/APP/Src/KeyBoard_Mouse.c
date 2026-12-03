#include "Some_Functions.h"
#include "KeyBoard_Mouse.h"

/*
 * 云台键鼠模块：鼠标移动更新云台目标，右键控制自瞄，C 键切换底盘脱离。
 * DT7、VT03 分别保存 C 键状态，松开且按下时间小于 500 ms 时触发。
 * 本模块仅由 Gimbal_Task 调用。
 */

/* ==================== 第一套：DT7 键鼠 ==================== */

DT7_PC_Ctrl_t DT7_Pc_Ctrl;

/* DT7 键鼠初始化 */
void DT7_Pc_Init_Gimbal(DT7_PC_Ctrl_t *DT7_pc_ctrl)
{
    DT7_pc_ctrl->C = 0;
    DT7_pc_ctrl->c_t = 0;
}

/* DT7 键鼠功能处理 */
void DT7_Pc_Gimbal(DT7_Ctrl_t *DT7_crtl,
												DT7_PC_Ctrl_t *DT7_pc_ctrl)
{
    /****** 鼠标右键：允许自瞄 ******/
    if (DT7_crtl->mouse.press_r)
        Aim_Permission = 1;
    else
        Aim_Permission = 0;

    /****** C键：切换底盘断电标志 ******/
    if ((DT7_crtl->key.v & KEY_PRESSED_OFFSET_C)
        && !DT7_pc_ctrl->C)
    {
        DT7_pc_ctrl->C = 1;
        DT7_pc_ctrl->c_t = HAL_GetTick();
    }
    else if (!(DT7_crtl->key.v & KEY_PRESSED_OFFSET_C)
             && DT7_pc_ctrl->C)
    {
        DT7_pc_ctrl->C = 0;

        if (HAL_GetTick() - DT7_pc_ctrl->c_t < 500U)
        {
            if (!break_chassis_flag)
                break_chassis_flag = 1;
            else
                break_chassis_flag = 0;
        }
    }
}

/* DT7 鼠标输入与云台目标赋值 */
void DT7_Pc_Goal_Site(const DT7_Ctrl_t *DT7_crtl,
                      Gimbal_Status_t *gs)
{
    /* 鼠标输入死区处理 */
    gs->Pc_Pitch = Limit_Min(DT7_crtl->mouse.y, PC_DEADBAND);
    gs->Pc_Yaw   = Limit_Min(DT7_crtl->mouse.x, PC_DEADBAND);

    /* Yaw 目标角度 */
    gs->yaw_ref = Half_Circle_ANGLE(
        gs->yaw_ref - PC_YAW_SENSITIVITY * gs->Pc_Yaw);

    /* Pitch 目标角度 */
    gs->pitch_ref += PC_PITCH_SENSITIVITY * gs->Pc_Pitch;
}

/*******************************************************************************************************
发射机构键鼠状态初始化
********************************************************************************************************/
void Boost_Pc_Init(Boost_PC_Ctrl_t *pc_ctrl)
{
	pc_ctrl->Q = 0;
	pc_ctrl->B = 0;
	
	pc_ctrl->q_t = 0;
	pc_ctrl->b_t = 0;
}

/*******************************************************************************************************
DT7发射机构键鼠模式
********************************************************************************************************/
void DT7_Pc_Boost(DT7_Ctrl_t *rc_ctrl,
									Boost_PC_Ctrl_t *pc_ctrl,
									Shoot_Condition_t *sc,Flag_Bit_t *flag)
{
	//鼠标左键开火
	if(rc_ctrl->mouse.press_l) flag->Fire_Permission = 1;
	else                       flag->Fire_Permission = 0;
	
	/******Q键检测，切换摩擦轮开关******/
	if((rc_ctrl->key.v&KEY_PRESSED_OFFSET_Q) && !pc_ctrl->Q)
	{
		pc_ctrl->Q = 1;
		pc_ctrl->q_t = HAL_GetTick();
	}
	else if(!(rc_ctrl->key.v&KEY_PRESSED_OFFSET_Q) && pc_ctrl->Q)
	{
		pc_ctrl->Q = 0;
		if(HAL_GetTick()-pc_ctrl->q_t < 500)
		{
			if(*sc != Close) *sc = Close;
			else             *sc = Open;
		}
	}
	
	/******B键检测，切换单发连发******/
	if((rc_ctrl->key.v&KEY_PRESSED_OFFSET_B) && !pc_ctrl->B)
	{
		pc_ctrl->B = 1;
		pc_ctrl->b_t = HAL_GetTick();
	}
	else if(!(rc_ctrl->key.v&KEY_PRESSED_OFFSET_B) && pc_ctrl->B)
	{
		pc_ctrl->B = 0;
		if(HAL_GetTick()-pc_ctrl->b_t < 500)
		{
			if(!flag->Single_Flag) flag->Single_Flag = 1;
			else             flag->Single_Flag = 0;
		}
	}
}

/* ==================== 第二套：VT03 键鼠 =================== */

VT03_PC_Ctrl_t VT03_Pc_Ctrl;

/* VT03 键鼠初始化 */
void VT03_Pc_Init_Gimbal(VT03_PC_Ctrl_t *VT03_pc_ctrl)
{
    VT03_pc_ctrl->C = 0;

    VT03_pc_ctrl->c_t = 0;
}

/* VT03 键鼠功能处理 */
void VT03_Pc_Gimbal(const VT03_Ctrl_t *VT03_crtl,
                  VT03_PC_Ctrl_t *VT03_pc_ctrl)
{
    /****** 鼠标右键：允许自瞄 ******/
    if (VT03_crtl->mouse_right)
        Aim_Permission = 1;
    else
        Aim_Permission = 0;

    /****** C键：切换底盘断电标志 ******/
    if ((VT03_crtl->key & KEY_PRESSED_OFFSET_C)
        && !VT03_pc_ctrl->C)
    {
        VT03_pc_ctrl->C = 1;
        VT03_pc_ctrl->c_t = HAL_GetTick();
    }
    else if (!(VT03_crtl->key & KEY_PRESSED_OFFSET_C)
             && VT03_pc_ctrl->C)
    {
        VT03_pc_ctrl->C = 0;

        if (HAL_GetTick() - VT03_pc_ctrl->c_t < 500U)
        {
            if (!break_chassis_flag)
                break_chassis_flag = 1;
            else
                break_chassis_flag = 0;
        }
    }
}

/*******************************************************************************************************
VT03发射机构键鼠模式
********************************************************************************************************/
void VT03_Pc_Boost(VT03_Ctrl_t *vt_ctrl,
									 Boost_PC_Ctrl_t *pc_ctrl,
									 Shoot_Condition_t *sc,
									 Flag_Bit_t *flag)
{
	//鼠标左键开火
	if(vt_ctrl->mouse_left) flag->Fire_Permission = 1;
	else                    flag->Fire_Permission = 0;
	
	/******Q键检测，切换摩擦轮开关******/
	if((vt_ctrl->key&KEY_PRESSED_OFFSET_Q) && !pc_ctrl->Q)
	{
		pc_ctrl->Q = 1;
		pc_ctrl->q_t = HAL_GetTick();
	}
	else if(!(vt_ctrl->key&KEY_PRESSED_OFFSET_Q) && pc_ctrl->Q)
	{
		pc_ctrl->Q = 0;
		if(HAL_GetTick()-pc_ctrl->q_t < 500)
		{
			if(*sc != Close) *sc = Close;
			else             *sc = Open;
		}
	}
	
	/******B键检测，切换单发连发******/
	if((vt_ctrl->key&KEY_PRESSED_OFFSET_B) && !pc_ctrl->B)
	{
		pc_ctrl->B = 1;
		pc_ctrl->b_t = HAL_GetTick();
	}
	else if(!(vt_ctrl->key&KEY_PRESSED_OFFSET_B) && pc_ctrl->B)
	{
		pc_ctrl->B = 0;
		if(HAL_GetTick()-pc_ctrl->b_t < 500)
		{
			if(!flag->Single_Flag) flag->Single_Flag = 1;
			else             flag->Single_Flag = 0;
		}
	}
}

/* VT03 鼠标输入与云台目标赋值 */
void VT03_Pc_Goal_Site(const VT03_Ctrl_t *VT03_crtl,
                       Gimbal_Status_t *gs)
{
    /* 鼠标输入死区处理 */
    gs->Pc_Pitch = Limit_Min(VT03_crtl->mouse_y, PC_DEADBAND);
    gs->Pc_Yaw   = Limit_Min(VT03_crtl->mouse_x, PC_DEADBAND);

    /* Yaw 目标角度 */
    gs->yaw_ref = Half_Circle_ANGLE(
        gs->yaw_ref - PC_YAW_SENSITIVITY * gs->Pc_Yaw);

    /* Pitch 目标角度 */
    gs->pitch_ref += PC_PITCH_SENSITIVITY * gs->Pc_Pitch;
}
