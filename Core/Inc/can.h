/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.h
  * @brief   This file contains all the function prototypes for
  *          the can.c file
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Define to prevent recursive inclusion -------------------------------------*/
/* can.h */
#ifndef __CAN_H__
#define __CAN_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdbool.h>

/* 定义 CAN_t 结构体供全局使用 */
typedef struct {
    CAN_RxHeaderTypeDef CAN_RxMsg;
    uint8_t rxData[8];     // 修改为8字节，标准CAN帧通常是8字节
    CAN_TxHeaderTypeDef CAN_TxMsg;
    uint8_t txData[8];
    bool rxFrameFlag;
} CAN_t;

extern CAN_HandleTypeDef hcan1;
extern CAN_HandleTypeDef hcan2; // 如果你有用到CAN2
extern volatile CAN_t can;      // 加上 volatile 防止被优化

/* 函数声明 */
void MX_CAN1_Init(void);
void MX_CAN2_Init(void);
void can_SendCmd(uint8_t *cmd, uint8_t len); // 通用发送函数
void CAN_Filter_Config(void);

#ifdef __cplusplus
}
#endif

#endif /* __CAN_H__ */

/* Core/Inc/can.h */

/* USER CODE BEGIN Prototypes */
void CAN_Filter_Config(void);  // <--- 添加这一行
/* USER CODE END Prototypes */
