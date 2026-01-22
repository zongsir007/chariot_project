#ifndef __CHASSIS_H
#define __CHASSIS_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include "Emm_V5.h"
#include "wit_c_sdk.h"
#ifndef PI
#define PI 3.14159265358979323846f
#endif
/*
==================================================================================
* --- 底盘控制头文件 ---
*
* @brief:
* 此文件定义了底盘控制所需的所有宏定义、枚举、全局变量声明和函数原型。
* 包含了机器人模型的物理参数、电机ID、PID控制参数等核心配置。
*
==================================================================================
*/

// --- 物理常量与配置 ---
#define WHEEL_DIAMETER 10.0f                     // 轮子直径 (cm)
#define CHASSIS_WIDTH 19.0f                     // 底盘宽度 (cm)
#define CHASSIS_LENGTH 18.0f                    // 底盘长度 (cm)
#define WHEEL_CIRCUMFERENCE (WHEEL_DIAMETER * PI) // 轮子周长 (cm)

// --- 【核心修正】电机编码器换算单位 ---
// 根据电机手册和官方例程，闭环驱动器将一圈的旋转编码为65536个单位。
// 这个值是固定的，与驱动器的“细分”设置无关。
#define ENCODER_UNITS_PER_REVOLUTION 65536.0f

// --- 电机CAN ID 定义 ---
#define MOTOR_ID_FL 4  // 左前轮 (Front Left)
#define MOTOR_ID_FR 3  // 右前轮 (Front Right)
#define MOTOR_ID_BL 1  // 左后轮 (Back Left)
#define MOTOR_ID_BR 2  // 右后轮 (Back Right)

// --- PID 控制参数 (用于消除抖动，从非常低的值开始) ---
#define PID_KP_POS 2.0f                 // 位置环 P (比例) 增益
#define PID_KI_POS 0.0f               // 位置环 I (积分) 增益
#define PID_KD_POS 9.0f                 // 位置环 D (微分) 增益
#define PID_KP_POS_PRE 1.0f
#define PID_KI_POS_PRE 0.2f
#define PID_KD_POS_PRE 2.0f
#define PID_KP_ANG 1.0f                 // 角度环 P (比例) 增益
#define PID_KI_ANG 0.01f                // 角度环 I (积分) 增益
#define PID_KD_ANG 0.0f                 // 角度环 D (微分) 增益
#define PID_INTEGRAL_LIMIT_POS 30.0f    // 位置环积分项限幅
#define PID_INTEGRAL_LIMIT_ANG 18.0f    // 角度环积分项限幅

// --- 速度与容差限制 ---
#define MAX_SPEED_XY 120.0f              // 最大线速度 (cm/s)
#define MAX_SPEED_ANG 90.0f             // 最大角速度 (度/s)
#define TARGET_TOLERANCE_XY 2.0f        // 目标位置容差 (cm)
#define TARGET_TOLERANCE_ANG 2.0f       // 目标角度容差 (度)
#define TARGET_TOLERANCE_XY_P 0.1f      // 精确模式下的位置容差 (cm)
#define TARGET_TOLERANCE_ANG_P 0.4f     // 精确模式
#define TARGET_TOLERANCE_XY_S 3.2f        // 目标位置容差 (cm)
#define TARGET_TOLERANCE_ANG_S 5.0f
#define CHASSIS_ACCELERATION 100         // 电机加速度档位

#define CORRECTION_SPEED_RPM 100  // 修正时的运动速度 (RPM)
#define CORRECTION_ACCEL 0      // 修正时的加速度 (与主移动函数保持一致)

#define MIN_START_VEL 1.1f

// --- 枚举和结构体 ---
typedef enum {
    CHASSIS_IDLE,   // 空闲状态
    CHASSIS_MOVING  // 运动状态
} ChassisState;

// 【新增】PID模式枚举
typedef enum {
    PID_MODE_NORMAL,  // 普通模式
    PID_MODE_PRECISE,  // 精确模式
    PID_MODE_SINGLE
} ChassisPIDMode;

// --- 全局变量声明 ---
extern float chassis_x;
extern float chassis_y;
extern float chassis_angle_rad;
extern ChassisState chassis_state;
extern ChassisPIDMode chassis_pid_mode;
extern volatile int32_t g_motor_encoders[6];
extern volatile uint8_t g_motor_homing_status[6];
extern float error_x_sum;
extern float error_y_sum;
extern float error_ang_sum;


// --- 函数原型 ---
void Chassis_Reset_Odometry(float x, float y, float angle_deg);
void Chassis_Set_Target_Pose(float new_target_x, float new_target_y, float new_target_angle_deg);
void Chassis_Stop_Navigation(void);
bool Chassis_Is_Target_Reached(void);
bool Chassis_Is_Target_Reached_precise(void);
bool Chassis_Is_Target_Reached_single(void);
void Chassis_Update_Task(void);
void Chassis_Motion_Control(float vel_forward, float vel_left, float vel_ang);
void Chassis_Over_Off(void);
void Chassis_Correction(float dx, float dy, float d_theta);
void Chassis_Set_PID_Mode(ChassisPIDMode mode);

#endif // __CHASSIS_H
