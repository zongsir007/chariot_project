#include "config.h"
#include "Emm_V5.h"
#include "can.h"
#include "main.h"

/* * 注意：不再需要 motion_control.h 或 sensor_manager.h
 * 因为我们要直接操作电机，跳过那些复杂的封装
 */

// 引用外部 CAN 句柄
extern CAN_HandleTypeDef hcan1;

/**
 * @brief 用户应用初始化
 * 这里只执行一次：启动CAN -> 使能电机 -> 发送速度指令
 */
void User_App_Init(void)
{
    // 1. 启动 CAN 总线 (非常重要，否则发不出去)
    HAL_CAN_Start(&hcan1);

    // 2. 准备参数
    uint16_t speed = 500; // 转速 500 RPM
    uint8_t acc = 1;     // 加速度

    // 3. 使能四个电机 (开启扭矩)
    // 参数: (地址, 使能=true, 同步=false)
    Emm_V5_En_Control(MOTOR_FL_ID, true, false);
    Emm_V5_En_Control(MOTOR_FR_ID, true, false);
    Emm_V5_En_Control(MOTOR_RL_ID, true, false);
    Emm_V5_En_Control(MOTOR_RR_ID, true, false);

    HAL_Delay(500); // 延时 500ms 等待电机准备好

    // 4. 发送前进指令 (速度模式)
    // 速度模式下，电机收到指令后会一直转，直到收到停止指令或掉电

    // 左边电机 (FL, RL) -> 设置方向 0 (逆时针)
    Emm_V5_Vel_Control(MOTOR_FL_ID, 0, speed, acc, false);
    Emm_V5_Vel_Control(MOTOR_RL_ID, 1, speed, acc, false);

    // 右边电机 (FR, RR) -> 设置方向 1 (顺时针，物理安装反向)
    Emm_V5_Vel_Control(MOTOR_FR_ID, 0, speed, acc, false);
    Emm_V5_Vel_Control(MOTOR_RR_ID, 1, speed, acc, false);
}

/**
 * @brief 用户应用循环任务
 * 以前这里是跑剧本的，现在既然电机已经在 Init 里启动了，
 * 这里留空即可，电机自己会转。
 */
void User_App_Task(void)
{
    // 什么都不用做，保持空闲
    // 可以加个延时防止 CPU 占用率过高（虽然在裸机下无所谓）
    HAL_Delay(100);
}
