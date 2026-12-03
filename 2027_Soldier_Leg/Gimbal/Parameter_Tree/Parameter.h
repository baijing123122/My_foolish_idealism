#ifndef __PARAMETER_TREE_H
#define __PARAMETER_TREE_H

//车体参数

#define FL       420.0f //气弹簧的力(N)
#define M_car     26.0f //整车重量(KG)
#define R_wheel   0.06f //轮子半径(m)
#define L_wheel  0.488f //两个驱动轮之间距离(m)

#define Kt    0.2545043441f //金城减速箱的转矩常数(Nm/A)
#define Gear_Ratio  16.291f //金城减速箱的减速比

//正负方向零点位置
#define ZERO_HEAD_YAW   -1.50885439f 	//正方向零点位置
#define ZERO_BACK_YAW    1.58326149f 	//负方向零点位置
#define ZERO_RIGHT_YAW  -0.00306844711f	//右方向零点位置
#define ZERO_LEFT_YAW    -3.10822463f		//左方向零点位置
 
//目标参数

#define DX_UP_MAX       1.7f     //高腿杆最大X速度(m/s)
#define DX_MID_MAX      2.2f     //中腿杆最大X速度  
#define DX_DOWN_MAX     2.5f     //低腿杆最大X速度  

#define SHIFT_DX_UP_MAX       1.7f     //高腿杆最大X速度(m/s)
#define SHIFT_DX_MID_MAX      2.4f     //中腿杆最大X速度  
#define SHIFT_DX_DOWN_MAX     2.7f     //低腿杆最大X速度  

#define DYAW_UP_MAX     6.0f     //高腿杆最大YAW速度(rad/s)
#define DYAW_MID_MAX   10.0f     //中腿杆最大YAW速度  
#define DYAW_DOWN_MAX  11.0f     //低腿杆最大YAW速度  

#define SHIFT_DYAW_UP_MAX     6.0f     //高腿杆最大YAW速度(rad/s)
#define SHIFT_DYAW_MID_MAX   10.0f     //中腿杆最大YAW速度  
#define SHIFT_DYAW_DOWN_MAX  11.0f     //低腿杆最大YAW速度  

#define UP_LEG_LENGTH   0.330f    //高腿杆腿长(m)
#define MID_LEG_LENGTH  0.220f    //中腿杆腿长
#define DOWN_LEG_LENGTH 0.140f    //低腿杆腿长

#define PC_DX_RAMP_SENS    0.018f   //键鼠DX阶跃灵敏度
#define RC_DX_RAMP_SENS    0.020f   //遥控器DX阶跃灵敏度
#define PC_DYAW_RAMP_SENS  0.005f   //键鼠DYAW阶跃灵敏度
#define RC_DYAW_RAMP_SENS  0.005f   //遥控器DYAW阶跃灵敏度

// 跳跃参数
#define JUMP_TAKEOFF_F0     (-350.0f)     // 单腿起跳轴向力增量（N），伸腿为负
#define JUMP_RETRACT_F0       350.0f      // 单腿收腿轴向力增量（N），收腿为正
#define JUMP_TAKEOFF_LEN      0.30f       // 双腿伸至此长度后转收腿（m）
#define JUMP_RETRACT_LEN      0.125f       // 双腿收至此长度后进入保持（m）
#define JUMP_HOLD_LEN         0.12f       // 收腿保持目标（m）
#define JUMP_BUFFER_LEN       0.12f       // 缓冲目标腿长（m）
#define JUMP_HOLD_TIME_MS     500U        // 收腿保持时间（ms）
#define JUMP_BUFFER_TIME_MS   300U        // 从进入缓冲开始计时（ms）
#define JUMP_FORCE_TIMEOUT_MS 500U        // 起跳、收腿各自的最长施力时间（ms）

//离地参数
#define OFF_GROUND_FN_MAX    	100.0f  //地面对车体最大支持力(离地判断阈值)
#define OFF_GROUND_FN_COMP      50.0f  //离地后向下补偿的推力

//倒地自救参数
#define SELF_RESCUE_FN_COMP      40.0f  //倒地自救时收腿补偿力

#define BACK_SELF_RESCUE_SPEED  0.012f  //车体已翻倒自救速度(bz:调整此参数需要搭配调整PD值)
#define FRONT_SELF_RESCUE_SPEED 0.014f  //车体未翻倒自救速度(bz:调整此参数需要搭配调整PD值)

//判断倒地的各项参数
#define LEG_THETA_HEAD_MAX      -1.1f //腿杆向前的最大摆角
#define LEG_THETA_BACK_MAX       1.1f //腿杆向后的最大摆角
#define BUMP_LEG_THETA_BACK_MAX  2.4f //磕台阶模式下腿杆向后的最大摆角

//判断磕台阶的各项参数

#define BUMP_TWHEEL_MAX     35.0f //触发磕台阶判断的最大轮力矩值
#define BUMP_LEG_THETA_MAX  0.3f //触发磕台阶判断的最大腿杆摆角

#define BACK_LEG_TP         6.0f //磕上台阶腿杆往回摆的力
#define FRONT_LEG_TP      -15.0f //磕上台阶腿杆归正的力

#define RETRACT_LEG_LENGTH 0.12f //磕上台阶后收腿腿长

//判断打滑的各项参数

#define LRW_THRESHOLD 0.1f   //左右轮速差阈值
#define DVB_THRESHOLD 1.0f   //轮速与车体估计速度差值阈值
#define DBY_THRESHOLD 0.8f   //轮估计YAW速度与陀螺仪YAW速度差值阈值
#define DVW_THRESHOLD 0.0345f  //加速度估计的瞬时速度与轮部速度估计的瞬时速度的差值阈值

//判断卡腿的各项参数

#define BST_THRESHOLD        2       //卡腿判断时间阈值
#define BRING_TWHEEL_MAX     5.0f    //触发卡腿判断的最大轮力矩值
#define BRING_LEG_THETA_MAX  0.4f    //触发卡腿判断的最大腿杆摆角
#define BRING_LEG_THETA_MIN  0.15f   //退出卡腿判断的最小腿杆摆角

#define BRING_COMP_FN_MAX    35.0f   //卡腿后收腿补偿力最大值
#define BRING_COMP_TL_COEF 	 0.008f  //卡腿后收腿补偿腿长系数
#define BRING_COMP_FN_COEF   6.5f    //卡腿后收腿补偿力系数

#endif
