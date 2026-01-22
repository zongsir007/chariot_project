#ifndef __WIT_C_SDK_H
#define __WIT_C_SDK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "REG.h"


/** @defgroup WIT_HAL_Status HAL状态码定义
  * @{
  */
#define WIT_HAL_OK      (0)     /**< 正常，无错误 */
#define WIT_HAL_BUSY    (-1)    /**< 设备忙 */
#define WIT_HAL_TIMEOUT (-2)    /**< 操作超时 */
#define WIT_HAL_ERROR   (-3)    /**< 通用错误 */
#define WIT_HAL_NOMEM   (-4)    /**< 内存不足 */
#define WIT_HAL_EMPTY   (-5)    /**< 资源为空 (例如，未注册回调函数) */
#define WIT_HAL_INVAL   (-6)    /**< 无效参数 */
/**
  * @}
  */

/**
 * @brief 数据接收缓冲区大小
 */
#define WIT_DATA_BUFF_SIZE  256

/** @defgroup WIT_Protocol 协议类型定义
  * @{
  */
#define WIT_PROTOCOL_NORMAL 0   /**< WIT标准协议 */
#define WIT_PROTOCOL_MODBUS 1   /**< Modbus-RTU协议 */
#define WIT_PROTOCOL_CAN    2   /**< CAN协议 */
#define WIT_PROTOCOL_I2C    3   /**< I2C协议 */
/**
  * @}
  */


/* 串口功能 */
/**
 * @brief 定义串口写入函数的指针类型
 * @param p_ucData: 指向要发送数据的指针
 * @param uiLen: 要发送数据的长度
 */
typedef void (*SerialWrite)(uint8_t *p_ucData, uint32_t uiLen);

/**
 * @brief 注册串口写入函数
 * @param write_func: 用户实现的串口写入函数
 * @return 操作状态
 */
int32_t WitSerialWriteRegister(SerialWrite write_func);

/**
 * @brief 从串口接收数据，逐字节传入SDK处理
 * @param ucData: 接收到的单个字节数据
 */
void WitSerialDataIn(uint8_t ucData);

/* I2C 功能 */
/**
 * @brief 定义I2C写入函数的指针类型
 * @param ucAddr: I2C设备地址
 * @param ucReg: 要写入的寄存器地址
 * @param p_ucVal: 指向要写入数据的指针
 * @param uiLen: 写入数据的长度
 * @return 成功返回1，失败返回0
 */
typedef int32_t (*WitI2cWrite)(uint8_t ucAddr, uint8_t ucReg, uint8_t *p_ucVal, uint32_t uiLen);

/**
 * @brief 定义I2C读取函数的指针类型
 * @param ucAddr: I2C设备地址
 * @param ucReg: 要读取的寄存器地址
 * @param p_ucVal: 存储读取数据的缓冲区指针
 * @param uiLen: 要读取数据的长度
 * @return 成功返回1，失败返回0
 */
typedef int32_t (*WitI2cRead)(uint8_t ucAddr, uint8_t ucReg, uint8_t *p_ucVal, uint32_t uiLen);

/**
 * @brief 注册I2C读写函数
 * @param write_func: 用户实现的I2C写入函数
 * @param read_func: 用户实现的I2C读取函数
 * @return 操作状态
 */
int32_t WitI2cFuncRegister(WitI2cWrite write_func, WitI2cRead read_func);

/* CAN 功能 */
/**
 * @brief 定义CAN写入函数的指针类型
 * @param ucStdId: CAN标准帧ID
 * @param p_ucData: 指向要发送数据的指针
 * @param uiLen: 数据长度
 */
typedef void (*CanWrite)(uint8_t ucStdId, uint8_t *p_ucData, uint32_t uiLen);

/**
 * @brief 注册CAN写入函数
 * @param write_func: 用户实现的CAN写入函数
 * @return 操作状态
 */
int32_t WitCanWriteRegister(CanWrite write_func);

/* 延时函数 */
/**
 * @brief 定义毫秒延时函数的指针类型
 * @param ucMs: 需要延时的毫秒数
 */
typedef void (*DelaymsCb)(uint16_t ucMs);

/**
 * @brief 注册毫秒延时函数
 * @param delayms_func: 用户实现的毫秒延时函数
 * @return 操作状态
 */
int32_t WitDelayMsRegister(DelaymsCb delayms_func);


/**
 * @brief 从CAN总线接收数据，传入SDK处理
 * @param ucData: 包含8个字节的CAN数据帧
 * @param ucLen: 数据帧的长度 (通常为8)
 */
void WitCanDataIn(uint8_t ucData[8], uint8_t ucLen);


/**
 * @brief 定义寄存器数据更新回调函数的指针类型
 * @param uiReg: 更新的起始寄存器地址
 * @param uiRegNum: 更新的寄存器数量
 */
typedef void (*RegUpdateCb)(uint32_t uiReg, uint32_t uiRegNum);

/**
 * @brief 注册寄存器数据更新回调函数
 * @param update_func: 用户定义的回调函数，当传感器数据更新时被调用
 * @return 操作状态
 */
int32_t WitRegisterCallBack(RegUpdateCb update_func);

/**
 * @brief 向指定寄存器写入数据
 * @param uiReg: 要写入的寄存器地址
 * @param usData: 要写入的16位数据
 * @return 操作状态
 */
int32_t WitWriteReg(uint32_t uiReg, uint16_t usData);

/**
 * @brief 从指定寄存器开始读取数据
 * @param uiReg: 要读取的起始寄存器地址
 * @param uiReadNum: 要读取的寄存器数量
 * @return 操作状态
 */
int32_t WitReadReg(uint32_t uiReg, uint32_t uiReadNum);

/**
 * @brief 初始化SDK
 * @param uiProtocol: 使用的通信协议 (例如 WIT_PROTOCOL_NORMAL, WIT_PROTOCOL_MODBUS)
 * @param ucAddr: 设备地址 (Modbus或I2C地址)
 * @return 操作状态
 */
int32_t WitInit(uint32_t uiProtocol, uint8_t ucAddr);

/**
 * @brief 反初始化SDK，清除所有配置
 */
void WitDeInit(void);



/**
  ******************************************************************************
  * @file    wit_c_sdk.h
  * @author  Wit
  * @version V1.0
  * @date    05-May-2022
  * @brief   此文件提供了所有配置传感器的功能函数。
  ******************************************************************************
  * @attention
  *
  * 官网: http://wit-motion.cn/
  *
  ******************************************************************************
  */

/**
 * @brief 开始加速度计校准
 * @return 操作状态
 */
int32_t WitStartAccCali(void);

/**
 * @brief 结束并保存加速度计校准
 * @return 操作状态
 */
int32_t WitStopAccCali(void);

/**
 * @brief 开始磁场校准
 * @return 操作状态
 */
int32_t WitStartMagCali(void);

/**
 * @brief 结束磁场校准
 * @return 操作状态
 */
int32_t WitStopMagCali(void);

/**
 * @brief 设置串口波特率
 * @param uiBaudIndex: 波特率索引 (参见REG.h中的WIT_BAUD_*)
 * @return 操作状态
 */
int32_t WitSetUartBaud(int32_t uiBaudIndex);

/**
 * @brief 设置传感器内部滤波器带宽
 * @param uiBaudWidth: 带宽索引 (参见REG.h中的BANDWIDTH_*)
 * @return 操作状态
 */
int32_t WitSetBandwidth(int32_t uiBaudWidth);

/**
 * @brief 设置数据输出速率
 * @param uiRate: 输出速率索引 (参见REG.h中的RRATE_*)
 * @return 操作状态
 */
int32_t WitSetOutputRate(int32_t uiRate);

/**
 * @brief 设置回传数据内容
 * @param uiRsw: 回传内容开关，可使用'|'组合 (参见REG.h中的RSW_*)
 * @return 操作状态
 */
int32_t WitSetContent(int32_t uiRsw);

/**
 * @brief 设置CAN总线波特率
 * @param uiBaudIndex: CAN波特率索引 (参见REG.h中的CAN_BAUD_*)
 * @return 操作状态
 */
int32_t WitSetCanBaud(int32_t uiBaudIndex);

/**
 * @brief Z轴角度归零
 * @return 操作状态
 */
int32_t WitStartANGLEZCali(void);
int32_t WitStopANGLEZCali(void);

/**
 * @brief 设置当前角度为参考角度
 * @return 操作状态
 */
int32_t WitStartREFANGLECali(void);
int32_t WitStopREFANGLECali(void);

/**
 * @brief 切换到6轴算法
 * @return 操作状态
 */
int32_t WitStartALGRITHM6Cali(void);
int32_t WitStopALGRITHM6Cali(void);

/**
 * @brief 开启/关闭静止检测
 * @return 操作状态
 */
int32_t WitStartRKMODECali(void);
int32_t WitStopRKMODECali(void);

/**
 * @brief 初始化YAW轴
 * @return 操作状态
 */
int32_t WitStartIYAWCali(void);

/**
 * @brief 检查一个值是否在指定范围内
 * @param sTemp: 要检查的值
 * @param sMin: 最小值
 * @param sMax: 最大值
 * @return 在范围内返回1，否则返回0
 */
char CheckRange(short sTemp,short sMin,short sMax);

/**
 * @brief 全局数组，用于存储所有寄存器的值
 */
extern int16_t sReg[REGSIZE];

#ifdef __cplusplus
}
#endif

#endif /* __WIT_C_SDK_H */