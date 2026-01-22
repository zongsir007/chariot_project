#include "Door.h" // 包含对应的头文件
#include "tim.h"  // 必须包含这个，因为要用到 htim1 变量

// 内部使用的辅助函数，不需要暴露给 .h
static void Set_Door_PWM(uint32_t channel, uint32_t pulse) {
    __HAL_TIM_SET_COMPARE(&htim1, channel, pulse);
}

/**
 * @brief 初始化挡板舵机
 * @note  必须在 main.c 的 MX_TIM1_Init() 之后调用
 */
void Door_Init(void)
{
    // 1. 开启 PWM 输出通道
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_3); // 左门
    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4); // 右门

    // 2. !!! 重要 !!! 高级定时器(TIM1/TIM8)必须开启主输出使能
    // 如果没有这句话，PE13/PE14 是不会有波形输出的
    __HAL_TIM_MOE_ENABLE(&htim1);

    // 3. 上电默认关闭状态
    Door_Close();
}

/**
 * @brief 执行开门动作（带逻辑顺序）
 */
void Door_Open(void)
{
    // 逻辑：右门先开 -> 延时 -> 左门开 (避免打架，根据实际结构调整)
    Set_Door_PWM(TIM_CHANNEL_4, DOOR_R_OPEN);
    HAL_Delay(DOOR_DELAY);
    Set_Door_PWM(TIM_CHANNEL_3, DOOR_L_OPEN);


}

/**
 * @brief 执行关门动作
 */
void Door_Close(void)
{
    // 逻辑：左门先关 -> 延时 -> 右门关
    Set_Door_PWM(TIM_CHANNEL_3, DOOR_L_CLOSE);
    HAL_Delay(DOOR_DELAY);
    Set_Door_PWM(TIM_CHANNEL_4, DOOR_R_CLOSE);
}

/**
 * @brief 测试函数，放在 main while(1) 里检测舵机是否正常
 */
void Door_Test(void)
{
    Door_Open();
    HAL_Delay(2000);
    Door_Close();
    HAL_Delay(2000);
}
