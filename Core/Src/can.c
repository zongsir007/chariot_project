/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  * of the CAN instances.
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
/* Includes ------------------------------------------------------------------*/
#include "can.h"
#include "main.h"

/* USER CODE BEGIN 0 */
#include "config.h"    // ✅ 必须引用，获取 MOTOR_ID 定义
#include "Chassis.h"   // ✅ 必须引用，获取 g_motor_encoders 变量
/* USER CODE BEGIN 0 */

#define CAN_TIMEOUT_MS 10
__IO CAN_t can = {0};
/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 2;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_15TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_5TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = ENABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */

  /* USER CODE END CAN1_Init 2 */

}



/* stm32f4xx_hal_msp.c */

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  // 判断如果是 CAN1
  if(canHandle->Instance==CAN1)
  {
    /* USER CODE BEGIN CAN1_MspInit 0 */
    /* USER CODE END CAN1_MspInit 0 */

    /* 1. 开启时钟 */
    __HAL_RCC_CAN1_CLK_ENABLE();  // 开启 CAN1 时钟
    __HAL_RCC_GPIOD_CLK_ENABLE(); // 开启 GPIOD 时钟 (PD0, PD1)

    /* 2. 配置 GPIO: PD0(RX), PD1(TX) */
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;       // 复用推挽
    GPIO_InitStruct.Pull = GPIO_PULLUP;           // 上拉 (对 RX 很重要)
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;    // 映射到 AF9 (CAN1)

    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* 3. 配置中断 */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);

    /* USER CODE BEGIN CAN1_MspInit 1 */
    /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

void USER_CAN1_Filter_Init(void)
{
	CAN_FilterTypeDef sFilterConfig;

	// 配置一个“全通”过滤器，以接收所有ID。
    // 这样做是为了同时接收底盘电机(扩展帧)和DM4310电机(标准帧)的报文。
    // 具体的报文区分将在CAN1_RX0_IRQHandler中断服务程序中通过软件实现。
	sFilterConfig.FilterBank = 0;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
	sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
	sFilterConfig.FilterIdHigh = 0x0000;
	sFilterConfig.FilterIdLow = 0x0000;
	sFilterConfig.FilterMaskIdHigh = 0x0000;
	sFilterConfig.FilterMaskIdLow = 0x0000;
	sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;
	sFilterConfig.FilterActivation = ENABLE;
	sFilterConfig.SlaveStartFilterBank = 14;

	if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
	{
		Error_Handler();
	}
}

/**
  * @brief   CAN发送多个字节 (【最终修正版 - 恢复电机运动】)
  * @note    此版本遵循电机协议，将功能码作为数据负载的第一个字节发送。
  * ExtId的低8位作为数据包序号（通常为0）。
  */
void
can_SendCmd( uint8_t *cmd, uint8_t len)
{
    static uint32_t TxMailbox; __IO uint8_t i = 0, j = 0, k = 0, l = 0, packNum = 0;

    // ³ýÈ¥IDµØÖ·ºÍ¹¦ÄÜÂëºóµÄÊý¾Ý³¤¶È
    j = len - 2;

    // ·¢ËÍÊý¾Ý
    while(i < j)
    {
        // Êý¾Ý¸öÊý
        k = j - i;

        // Ìî³ä»º´æ
        can.CAN_TxMsg.StdId = 0x00;
        can.CAN_TxMsg.ExtId = ((uint32_t)cmd[0] << 8) | (uint32_t)packNum;
        can.txData[0] = cmd[1];
        can.CAN_TxMsg.IDE = CAN_ID_EXT;
        can.CAN_TxMsg.RTR = CAN_RTR_DATA;

        // Ð¡ÓÚ8×Ö½ÚÃüÁî
        if(k < 8)
        {
            for(l=0; l < k; l++,i++) { can.txData[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = k + 1;
        }
        // ´óÓÚ8×Ö½ÚÃüÁî£¬·Ö°ü·¢ËÍ£¬Ã¿°üÊý¾Ý×î¶à·¢ËÍ8¸ö×Ö½Ú
        else
        {
            for(l=0; l < 7; l++,i++) { can.txData[l + 1] = cmd[i + 2]; } can.CAN_TxMsg.DLC = 8;
        }

        // ·¢ËÍÊý¾Ý
        while(HAL_CAN_AddTxMessage((&hcan1), (CAN_TxHeaderTypeDef *)(&can.CAN_TxMsg), (uint8_t *)(&can.txData), (&TxMailbox)) != HAL_OK);

        // ¼ÇÂ¼·¢ËÍµÄµÚ¼¸°üµÄÊý¾Ý
        ++packNum;
    }
}

/**
  * @brief   为DM4310电机在CAN1上发送数据 (*** 新增函数 ***)
  * @note    此函数用于发送DM4310所需的标准ID报文。
  * @param   id:  CAN报文的标准ID (Standard ID)
  * @param   data: 指向要发送数据的指针
  * @param   len: 数据长度 (DLC)
  */

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t rx_data[8];

    // 从CAN1的FIFO0中获取消息 (注意这里的hcan是从参数传入的)
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_data) == HAL_OK)
    {
        // 1. 判断是否为底盘电机的扩展帧(Extended ID)
        if (rx_header.IDE == CAN_ID_EXT)
        {
            uint8_t motor_addr = (uint8_t)(rx_header.ExtId >> 8);
            uint8_t function_code_in_data = rx_data[0];

            int8_t target_index = -1;
            switch(motor_addr)
            {
                case MOTOR_ID_FL: target_index = 0; break;
                case MOTOR_ID_FR: target_index = 1; break;
                case MOTOR_ID_BL: target_index = 2; break;
                case MOTOR_ID_BR: target_index = 3; break;
            }

            if (target_index != -1)
            {
                if (function_code_in_data == 0x36) // 确认是位置信息回复
                {
                    if(rx_header.DLC >= 6)
                    {
                        uint8_t sign = rx_data[1];
                        int32_t encoder_raw_value = (int32_t)( ((uint32_t)rx_data[2] << 24) |
                                                             ((uint32_t)rx_data[3] << 16) |
                                                             ((uint32_t)rx_data[4] << 8)  |
                                                             ((uint32_t)rx_data[5]) );
                        if (sign == 0x01)
                        {
                          g_motor_encoders[target_index] = -encoder_raw_value;
                        }
                        else
                        {
                          g_motor_encoders[target_index] = encoder_raw_value;
                        }
                    }
                }
            }
        }
    }
}
/* USER CODE END 1 */
/* Core/Src/can.c 最下方 */

/* USER CODE BEGIN 1 */

/**
 * @brief CAN 过滤器配置 (接收所有 ID)
 * @note  必须在 HAL_CAN_Start 之前调用
 */
void CAN_Filter_Config(void)
{
    CAN_FilterTypeDef  sFilterConfig;

    sFilterConfig.FilterBank = 0;                       // 使用过滤器组 0
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;   // 掩码模式
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;  // 32位宽
    sFilterConfig.FilterIdHigh = 0x0000;                // ID 高位
    sFilterConfig.FilterIdLow = 0x0000;                 // ID 低位
    sFilterConfig.FilterMaskIdHigh = 0x0000;            // 掩码高位 (0表示接收所有)
    sFilterConfig.FilterMaskIdLow = 0x0000;             // 掩码低位
    sFilterConfig.FilterFIFOAssignment = CAN_RX_FIFO0;  // 消息存入 FIFO0
    sFilterConfig.FilterActivation = ENABLE;            // 激活
    sFilterConfig.SlaveStartFilterBank = 14;            // 从 CAN 开始的 Bank (单CAN忽略)

    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
}

/* USER CODE END 1 */
