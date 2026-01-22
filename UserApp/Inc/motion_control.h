#ifndef __MOTION_CONTROL_H
#define __MOTION_CONTROL_H

#include "main.h"
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 差速核心驱动函数
 * @param v_linear 线速度分量 (-WHEEL_SPEED_MAX 到 WHEEL_SPEED_MAX)
 * @param v_angular 角速度分量 (-WHEEL_SPEED_MAX 到 WHEEL_SPEED_MAX)
 */
void Chassis_Drive(int16_t v_linear, int16_t v_angular);

/**
 * @brief 直行控制
 * @param speed 前进速度 (正值前进，负值后退)
 */
void Move_Forward(int16_t speed);
void Move_Backward(int16_t speed);

/**
 * @brief 原地转向控制
 * @param rotate_speed 转向速度 (正值左转，负值右转)
 */
void Rotate_Left(int16_t rotate_speed);
void Rotate_Right(int16_t rotate_speed);

/**
 * @brief 混合转向控制 (边走边转)
 * @param linear_speed 线速度分量
 * @param rotate_speed 转向速度分量
 */
void Turn_Left(int16_t linear_speed, int16_t rotate_speed);
void Turn_Right(int16_t linear_speed, int16_t rotate_speed);

/**
 * @brief 立即停止所有电机
 */
void Chassis_Stop(void);

/**
 * @brief 初始化运动控制系统
 */
void Motion_Control_Init(void);

/**
 * @brief 关闭所有电机并使能
 */
void Motion_Control_Deinit(void);

/**
 * @brief 设置单个电机位置模式（可选功能）
 * @param addr 电机地址
 * @param direction 方向 (0=CW, 1=CCW)
 * @param speed 速度 (RPM)
 * @param pulses 脉冲数（位置）
 */
void Motor_Set_Position(uint8_t addr, uint8_t direction, uint16_t speed, uint32_t pulses);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_CONTROL_H */
