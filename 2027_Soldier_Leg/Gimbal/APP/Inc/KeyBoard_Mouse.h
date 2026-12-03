#ifndef KEYBOARD_MOUSE_H
#define KEYBOARD_MOUSE_H
#include "DT7.h"
#include "VT03.h"
#include "Gimbal_Task.h"
#include "Boost_Task.h"

/* ==================== 第一套：DT7 键鼠 ==================== */

typedef struct
{
    bool C;

    uint32_t c_t;
} DT7_PC_Ctrl_t;

extern DT7_PC_Ctrl_t DT7_Pc_Ctrl;

void DT7_Pc_Init_Gimbal(DT7_PC_Ctrl_t *DT7_pc_ctrl);

void DT7_Pc_Gimbal(DT7_Ctrl_t *DT7_crtl,
                 DT7_PC_Ctrl_t *DT7_pc_ctrl);

void DT7_Pc_Goal_Site(const DT7_Ctrl_t *DT7_crtl,
                      Gimbal_Status_t *gs);

/* ==================== 第二套：VT03 键鼠 =================== */

typedef struct
{
    bool C;

    uint32_t c_t;
} VT03_PC_Ctrl_t;

extern VT03_PC_Ctrl_t VT03_Pc_Ctrl;

void VT03_Pc_Init_Gimbal(VT03_PC_Ctrl_t *VT03_pc_ctrl);

void VT03_Pc_Gimbal(const VT03_Ctrl_t *VT03_crtl,
                  VT03_PC_Ctrl_t *VT03_pc_ctrl);

void VT03_Pc_Goal_Site(const VT03_Ctrl_t *VT03_crtl,
                       Gimbal_Status_t *gs);

/* ==================== 鼠标控制发射 =================== */
//发射机构键鼠状态




#endif
