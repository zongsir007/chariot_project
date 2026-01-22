#ifndef __DOOR_H
#define __DOOR_H

#include "main.h" // 包含 main.h 以获取 HAL 库和引脚定义

// --- 挡板舵机参数定义 ---
// 假设 Period = 20000-1 (20ms), Prescaler = 168-1
// 脉宽范围通常是 500-2500 (对应 0.5ms - 2.5ms)

// 左门 (PE13 / TIM1_CH3)
#define DOOR_L_CLOSE 1000
#define DOOR_L_OPEN  2000

// 右门 (PE14 / TIM1_CH4)
#define DOOR_R_CLOSE 1000
#define DOOR_R_OPEN  2000

#define DOOR_DELAY   200  // 动作间隔(ms)

// --- 函数声明 ---
void Door_Init(void);          // 初始化
void Door_Open(void);          // 开门
void Door_Close(void);         // 关门
void Door_Test(void);          // 测试用（循环开合）

#endif /* __DOOR_H */
