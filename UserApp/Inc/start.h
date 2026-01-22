#ifndef __START_H
#define __START_H

#include "main.h"

// ================= 引脚配置 (已根据你的要求锁定为 PE 口) =================

// 超声波 1 (左侧) -> PE2 / PE3
#define US_L_TRIG_PORT   GPIOE
#define US_L_TRIG_PIN    GPIO_PIN_2
#define US_L_ECHO_PORT   GPIOE
#define US_L_ECHO_PIN    GPIO_PIN_3

// 超声波 2 (右侧) -> PE5 / PE6
#define US_R_TRIG_PORT   GPIOE
#define US_R_TRIG_PIN    GPIO_PIN_5
#define US_R_ECHO_PORT   GPIOE
#define US_R_ECHO_PIN    GPIO_PIN_6

// 启动阈值 (单位: cm)
// 题目要求"不超过一米"，即 <= 100cm
#define START_DISTANCE   15
// ===================================================================

// 函数声明
void Start_Check(void);

#endif
