/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_main.h
  * @brief   应用层主逻辑头文件
  * 包含了机器人状态机定义、全局变量声明及核心任务接口
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __APP_MAIN_H
#define __APP_MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include <stdbool.h>

/* Exported types ------------------------------------------------------------*/

/**
 * @brief 机器人运行状态枚举
 * 用于状态机逻辑控制
 */
typedef enum {
    STATE_STARTUP = 0,       // 启动/自检状态
    STATE_WAIT_FOR_HAND,     // 等待手部遮挡触发 (超声波/红外)
    STATE_EXECUTE_SCRIPT,    // 正在执行预设剧本动作
    STATE_MISSION_COMPLETE,  // 任务完成 (停止)
    STATE_ERROR              // 故障/急停状态
} RobotState_t;

/* Exported constants --------------------------------------------------------*/

/* * 注意：标定参数建议保留在 .c 文件中，除非你需要通过其他模块修改它们。
 * 如果需要在多个文件共享标定参数，请取消注释并将定义移至此处。
 */
// #define CALIB_LINEAR_SPEED  300
// #define CALIB_ROTATE_SPEED  150

/* Exported variables --------------------------------------------------------*/

/**
 * @brief 全局状态变量 (extern声明)
 * 可以在 main.c 中监控这些变量来点灯或打印调试信息
 */
extern volatile RobotState_t g_robot_state; // 当前机器人状态
extern volatile uint8_t g_step;             // 当前剧本执行到的步骤号

/* Exported functions prototypes ---------------------------------------------*/

/**
 * @brief  应用层初始化函数
 * @note   在 main.c 的 while(1) 之前调用
 * 负责初始化电机、传感器和状态变量
 */
void User_App_Init(void);

/**
 * @brief  应用层主任务函数
 * @note   在 main.c 的 while(1) 循环中调用
 * 包含非阻塞的状态机逻辑
 */
void User_App_Task(void);

#ifdef __cplusplus
}
#endif

#endif /* __APP_MAIN_H */
