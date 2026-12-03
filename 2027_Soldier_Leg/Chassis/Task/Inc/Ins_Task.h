/**
 ******************************************************************************
 * @file    ins_task.h
 * @author  Wang Hongxi
 * @version V2.0.0
 * @date    2022/2/23
 * @brief
 ******************************************************************************
 * @attention
 *
 ******************************************************************************
 */
#ifndef __INS_TASK_H
#define __INS_TASK_H

#include "stdint.h"
#include "BMI088driver.h"
#include "QuaternionEKF.h"
#include "stdbool.h"

#define X 0
#define Y 1
#define Z 2

#define INS_TASK_PERIOD 1

typedef struct
{
    float q[4]; // 四元数估计值

    float Gyro[3];  // 角速度
    float Accel[3]; // 加速度
    float MotionAccel_b[3]; // 机体坐标加速度
    float MotionAccel_n[3]; // 绝对系加速度

    float AccelLPF; // 加速度低通滤波系数

    // 加速度在绝对系的向量表示
    float xn[3];
    float yn[3];
    float zn[3];

    float atanxz;
    float atanyz;

    // 位姿
    float Roll;
    float Pitch;
    float Yaw;
    float YawTotalAngle;
} INS_t;


/**
 * @brief 用于修正安装误差的参数,demo中可无视
 * 
 */
typedef struct
{
    uint8_t flag;

    float scale[3];

    float Yaw;
    float Pitch;
    float Roll;
} IMU_Param_t;

extern INS_t INS;
extern bool Ins_ready_flag; //当前线程初始化完成标志

void INS_Init(void);
void INS_Task(void);
void IMU_Temperature_Ctrl(void);

void QuaternionUpdate(float *q, float gx, float gy, float gz, float dt);
void QuaternionToEularAngle(float *q, float *Yaw, float *Pitch, float *Roll);
void EularAngleToQuaternion(float Yaw, float Pitch, float Roll, float *q);
void BodyFrameToEarthFrame(const float *vecBF, float *vecEF, float *q);
void EarthFrameToBodyFrame(const float *vecEF, float *vecBF, float *q);

/*

                        陀螺仪读出的是角速度 -> 积分 -> 车体角度
                                                        ^
                                                        |
加速度计读出的是线加速度 -> 根据重力在各轴的分量 -> 提供倾斜参考，修正姿态 

为什么要用王工的这套陀螺仪算法

其实正常情况下，直接读BMI088的值也是可以的,但是陀螺仪静止时，输出通常不是严格的 0，其中有一个缓慢变化的偏差，叫零偏。
启动时进行校准，就是测出这个偏差，再从后续读数里减掉，才能算出最准的值

1.王的陀螺仪使用了恒温控制，这可以让零偏尽量稳定，这就可以使开始读取的零偏值更准

2.使用EKF算法，将加速度计与陀螺仪进行融合，在遇到外界冲撞时，使用卡方检测跳过平时加速度计的校准

陀螺仪告诉你“现在转得多快”，把它不断积分，可以跟踪姿态变化，短时间响应很好；但零偏会不断积累。

残差 r = 实际测到的加速度方向 ? 当前姿态预测出的重力方向

预测方向：(0,    0, 1)
实际方向：(0.20, 0, 0.98)
残差：    (0.20, 0, -0.02)
这个差异可能来自测量噪声、姿态预测误差，也可能来自刹车产生的运动加速度。仅凭残差，还不能区分原因。

启动阶段：初始化 BMI088、零偏校准、初始化 EKF
          ↓
进入每轮姿态解算
          ↓
① 读取 BMI088 数据
   得到三轴角速度、三轴加速度、温度
          ↓
② 换算物理单位，扣除启动校准的零偏
   角速度 = 原始读数 × 灵敏度 ? 校准零偏
   加速度 = 原始读数 × 灵敏度 × 校准比例
          ↓
③ 修正安装方向和比例
   将 IMU 测量轴转换到程序约定的坐标轴
          ↓
④ 准备本轮 EKF 输入
   dt = 距离上一轮解算的时间

   ω = 修正后的角速度 ? EKF 在线估计的剩余零偏

   z = 加速度向量归一化
     = 本轮测得的加速度方向

   更新状态转移矩阵 F、过程噪声 Q、观测噪声 R
          ↓
⑤ 用陀螺仪预测当前状态 x_Prior
   x_Prior = f(x_上一轮, 角速度, dt)

   根据角速度和 dt 推算四元数变化
   状态中同时保留零偏估计
          ↓
⑥ 预测当前误差协方差 P_Prior
   P_Prior = F × P_上一轮 × F? + Q

   表示：经过这次预测后，
         算法认为自己的状态估计有多不确定
          ↓
⑦ 根据预测姿态更新观测雅可比矩阵 H
   H = ?h/?x，在 x_Prior 处计算

   表示：状态发生一点变化时，
         预测的重力方向会怎样变化
          ↓
⑧ 算出预期残差会有多大波动
   S = H × P_Prior × H? + R

   综合预测误差与观测噪声，
   得到残差协方差 S
          ↓
⑨ 根据预测四元数计算重力方向
   z_Prior = h(x_Prior)

   表示：如果预测姿态正确，
         IMU 应该看到什么方向的重力
          ↓
⑩ 计算加速度方向残差
   r = z ? z_Prior

   即：实际测得的方向 ? 预测的重力方向
          ↓
? 计算卡方指标
   J = r? × S?? × r

   判断：相对于预计的不确定性，
         这次方向差异是否过大
          ↓
? 结合卡方值、收敛状态和稳定状态，
   决定本轮是否采用加速度观测
          │
          ├─ 本轮拒绝观测修正
          │    x = x_Prior
          │    P = P_Prior
          │
          │    本轮只保留预测结果
          │
          └─ 本轮允许观测修正
               ↓
             ? 计算卡尔曼增益 K
                K = P_Prior × H? × S??

                再按当前代码的自适应规则
                调整增益，并限制零偏修正量
               ↓
             ? 用残差修正状态
                Δx = K × r
                x = x_Prior + Δx

                修正四元数和可估计的零偏状态
               ↓
             ? 更新误差协方差
                P = P_Prior ? K × H × P_Prior

                表示：利用这次观测修正后，
                      重新评估状态的不确定性
          │
          ↓
? 提取本轮结果
   得到四元数 q、在线零偏估计
   由 q 计算 Pitch、Roll、Yaw
   处理 Yaw 跨越 ±180°，得到连续航向角
          ↓
? 更新 INS 输出
   保存姿态角和四元数

   根据姿态把重力转换到机体坐标系
   从加速度中扣除重力、进行滤波
   再转换到地面坐标系
          ↓
保存本轮状态 x、误差协方差 P
作为下一轮的起点
          ↓
返回①，继续下一轮



*/

#endif
