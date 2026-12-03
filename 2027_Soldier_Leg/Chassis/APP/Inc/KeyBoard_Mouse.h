#ifndef __KEYBOARD_MOUSE_H
#define __KEYBOARD_MOUSE_H

#include <stdbool.h>
#include "DT7.h"
#include "VT03.h"



/* ==================== 第一套：DT7 键鼠 ==================== */
/* 独立记录 DT7 的按键边沿、按下时间。 */
typedef struct
{
	bool E;
	bool F;
	bool R;	
	bool V;
	bool z;
	bool SHIFT;
	bool CTRL;
	
	int e_t;
	int f_t;
	int r_t;
	int v_t;
	int z_t;
	int shift_t;
	int ctrl_t;
}DT7_PC_Ctrl_t;

extern DT7_PC_Ctrl_t DT7_Pc_Ctrl;

/* ==================== 第二套：VT03 键鼠 =================== */
/* 独立记录 VT03 的按键边沿、按下时间。 */
typedef struct
{
	bool E;
	bool F;
	bool R;	
	bool V;
	bool z;
	bool SHIFT;
	bool CTRL;
	
	int e_t;
	int f_t;
	int r_t;
	int v_t;
	int z_t;
	int shift_t;
	int ctrl_t;
}VT03_PC_Ctrl_t;

extern VT03_PC_Ctrl_t VT03_Pc_Ctrl;

#include "Chassis_Task.h"

void DT7_Pc_Init(DT7_PC_Ctrl_t *DT7_pc_ctrl);
void DT7_Pc_Mode(Flag_Bit_t *flag, DT7_Ctrl_t *DT7_crtl,
                 DT7_PC_Ctrl_t *DT7_pc_ctrl, Goal_Setting_t *goal);
void DT7_Pc_Goal_Site(const DT7_Ctrl_t *DT7_crtl, const Flag_Bit_t *flag,
                      Goal_Setting_t *goal, float follow_theta);

void VT03_Pc_Init(VT03_PC_Ctrl_t *VT03_pc_ctrl);
void VT03_Pc_Mode(Flag_Bit_t *flag, const VT03_Ctrl_t *VT03_crtl,
                  VT03_PC_Ctrl_t *VT03_pc_ctrl, Goal_Setting_t *goal);
void VT03_Pc_Goal_Site(const VT03_Ctrl_t *VT03_crtl, const Flag_Bit_t *flag,
                       Goal_Setting_t *goal, float follow_theta);

/* follow_theta 单位 rad；速度上限先写入 goal。
 * 两套输入状态独立，Flag_Bit_t / Goal_Setting_t 表示共同的底盘状态与输出。
 * DT7 输入：DT7.h 中的 DT7_Ctrl_t DT7_crtl。
 * VT03 输入：VT03.h 中的 VT03_Ctrl_t VT03_crtl。
 * 本模块不绑定串口，不启动任务，不包含电机输出。
 */
#endif
