#include "Emm_V5.h"

/**********************************************************
*** Emm_V5.0 步进闭环控制驱动实现
*** 对接 motion_control.c 使用，snF 默认为 false (立即执行)
**********************************************************/

/**
  * @brief    将当前位置清零
  * @param    addr  ：电机地址
  */
void Emm_V5_Reset_CurPos_To_Zero(uint8_t addr)
{
  uint8_t cmd[4] = {0};
  cmd[0] = addr;                       // 地址
  cmd[1] = 0x0A;                       // 功能码
  cmd[2] = 0x6D;                       // 辅助码
  cmd[3] = 0x6B;                       // 校验字节
  can_SendCmd(cmd, 4);
}
/**
  * @brief    读取系统参数
  * @param    addr ：电机地址
  * @param    s    ：想要读取的参数类型 (例如 S_VBUS 代表电压)
  */
void Emm_V5_Read_Sys_Params(uint8_t addr, SysParams_t s)
{
  uint8_t cmd[4] = {0};
  cmd[0] = addr;                       // 地址
  cmd[1] = 0x1F;                       // 功能码：读取系统参数
  cmd[2] = (uint8_t)s;                 // 辅助码：参数类型
  cmd[3] = 0x6B;                       // 校验字节

  // 注意：这里调用的 can_SendCmd 必须在 can.h 中有声明
  can_SendCmd(cmd, 4);
}

/**
  * @brief    解除堵转保护 (红灯闪烁后调用)
  */
void Emm_V5_Reset_Clog_Pro(uint8_t addr)
{
  uint8_t cmd[4] = {0};
  cmd[0] = addr;
  cmd[1] = 0x0E;
  cmd[2] = 0x52;
  cmd[3] = 0x6B;
  can_SendCmd(cmd, 4);
}

/**
  * @brief    修改控制模式
  * @param    ctrl_mode ：0是闭环，1是开环
  */
void Emm_V5_Modify_Ctrl_Mode(uint8_t addr, bool svF, uint8_t ctrl_mode)
{
  uint8_t cmd[5] = {0};
  cmd[0] = addr;
  cmd[1] = 0x46;
  cmd[2] = svF ? 0x01 : 0x00;           // 是否存储到ROM
  cmd[3] = ctrl_mode;                   // 0:闭环 / 1:开环
  cmd[4] = 0x6B;
  can_SendCmd(cmd, 5);
}

/**
  * @brief    电机使能控制
  * @param    state ：true通电锁死(蓝灯)，false释放(绿灯)
  */
void Emm_V5_En_Control(uint8_t addr, bool state, bool snF)
{
  uint8_t cmd[5] = {0};
  cmd[0] = addr;
  cmd[1] = 0xF3;
  cmd[2] = state ? 0x01 : 0x00;
  cmd[3] = snF ? 0x01 : 0x00;
  cmd[4] = 0x6B;
  can_SendCmd(cmd, 5);
}

/**
  * @brief    速度模式控制
  * @param    snF ：同步标志，motion_control传false即立即转动
  */
void Emm_V5_Vel_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, bool snF)
{
  uint8_t cmd[8] = {0};
  cmd[0] = addr;
  cmd[1] = 0xF6;
  cmd[2] = dir;
  cmd[3] = (uint8_t)(vel >> 8);
  cmd[4] = (uint8_t)(vel >> 0);
  cmd[5] = acc;
  cmd[6] = snF ? 0x01 : 0x00;
  cmd[7] = 0x6B;
  can_SendCmd(cmd, 8);
}

/**
  * @brief    位置模式控制 (13字节，由can_SendCmd自动分2包发送)
  */
void Emm_V5_Pos_Control(uint8_t addr, uint8_t dir, uint16_t vel, uint8_t acc, uint32_t clk, bool raF, bool snF)
{
  uint8_t cmd[13] = {0};
  cmd[0]  = addr;
  cmd[1]  = 0xFD;
  cmd[2]  = dir;
  cmd[3]  = (uint8_t)(vel >> 8);
  cmd[4]  = (uint8_t)(vel >> 0);
  cmd[5]  = acc;
  cmd[6]  = (uint8_t)(clk >> 24);
  cmd[7]  = (uint8_t)(clk >> 16);
  cmd[8]  = (uint8_t)(clk >> 8);
  cmd[9]  = (uint8_t)(clk >> 0);
  cmd[10] = raF ? 0x01 : 0x00;         // 相对/绝对运动
  cmd[11] = snF ? 0x01 : 0x00;         // 是否同步启动
  cmd[12] = 0x6B;
  can_SendCmd(cmd, 13);
}

/**
  * @brief    立即停止 (用于 Chassis_Stop)
  */
void Emm_V5_Stop_Now(uint8_t addr, bool snF)
{
  uint8_t cmd[4] = {0};
  cmd[0] = addr;
  cmd[1] = 0xFE;
  cmd[2] = snF ? 0x01 : 0x00;
  cmd[3] = 0x6B;
  can_SendCmd(cmd, 4);
}
