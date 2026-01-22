#include "motion_control.h"
#include "Emm_V5.h"
#include "config.h"
#include <math.h>

// 电机地址定义（使用config.h中的宏）
#define MOTOR_FL_ADDR MOTOR_FL_ID  // 前左轮
#define MOTOR_FR_ADDR MOTOR_FR_ID  // 前右轮
#define MOTOR_RL_ADDR MOTOR_RL_ID  // 后左轮
#define MOTOR_RR_ADDR MOTOR_RR_ID  // 后右轮

// 步进电机控制参数
#define STEPPER_ACCELERATION 50     // 加速度 (0-255)
#define MIN_SPEED_THRESHOLD  20     // 最低速度阈值，避免低速抖动

// 全局变量，记录电机是否已初始化
static bool motors_initialized = false;

/**
 * @brief 初始化所有电机（开环模式）
 * @note 必须在运动控制前调用一次
 */
static void Motors_Init(void)
{
    if (motors_initialized) {
        return;
    }

    // 1. 设置所有电机为开环模式
    Emm_V5_Modify_Ctrl_Mode(MOTOR_FL_ADDR, false, 1);  // 1=开环模式
    Emm_V5_Modify_Ctrl_Mode(MOTOR_FR_ADDR, false, 1);
    Emm_V5_Modify_Ctrl_Mode(MOTOR_RL_ADDR, false, 1);
    Emm_V5_Modify_Ctrl_Mode(MOTOR_RR_ADDR, false, 1);

    HAL_Delay(50);

    // 2. 使用 Emm_V5 的使能函数
    Emm_V5_En_Control(MOTOR_FL_ADDR, true, false);//左前
    Emm_V5_En_Control(MOTOR_FR_ADDR, true, false);//右前
    Emm_V5_En_Control(MOTOR_RL_ADDR, true, false);//左后
    Emm_V5_En_Control(MOTOR_RR_ADDR, true, false);//右后

    HAL_Delay(50);

    motors_initialized = true;
}

/**
 * @brief 设置单个电机速度
 * @param addr 电机地址
 * @param speed 速度值 (-WHEEL_SPEED_MAX 到 WHEEL_SPEED_MAX)
 */
static void Motor_Set_Speed(uint8_t addr, int16_t speed)
{
    uint8_t dir;
    uint16_t abs_speed;

    // 处理速度方向和绝对值
    if (speed >= 0) {
        dir = 0;  // CW方向
        abs_speed = (uint16_t)speed;
    } else {
        dir = 1;  // CCW方向
        abs_speed = (uint16_t)(-speed);
    }

    // 低速阈值处理：如果速度太低，直接停止
    if (abs_speed < MIN_SPEED_THRESHOLD) {
        Emm_V5_Stop_Now(addr, false);
        return;
    }

    // 确保不超过最大速度限制
    if (abs_speed > WHEEL_SPEED_MAX) {
        abs_speed = WHEEL_SPEED_MAX;
    }

    // 发送速度控制命令
    Emm_V5_Vel_Control(addr, dir, abs_speed, STEPPER_ACCELERATION, false);
}

/**
 * @brief 停止所有电机
 */
static void Motors_Stop_All(void)
{
    Emm_V5_Stop_Now(MOTOR_FL_ADDR, false);
    Emm_V5_Stop_Now(MOTOR_FR_ADDR, false);
    Emm_V5_Stop_Now(MOTOR_RL_ADDR, false);
    Emm_V5_Stop_Now(MOTOR_RR_ADDR, false);
}

/**
 * @brief 差速核心驱动函数
 * @param v_linear 线速度分量 (-WHEEL_SPEED_MAX 到 WHEEL_SPEED_MAX)
 * @param v_angular 角速度分量 (-WHEEL_SPEED_MAX 到 WHEEL_SPEED_MAX)
 */
void Chassis_Drive(int16_t v_linear, int16_t v_angular)
{
    // 确保电机已初始化
    if (!motors_initialized) {
        Motors_Init();
    }

    // 1. 差速叠加计算
    // 左边轮子 = 前进速度 - 转向速度 (左转时，左轮减速/倒转)
    // 右边轮子 = 前进速度 + 转向速度 (左转时，右轮加速/正转)
    int16_t left_v  = v_linear - v_angular;
    int16_t right_v = v_linear + v_angular;

    // 2. 限速处理
    if (left_v  > WHEEL_SPEED_MAX)  left_v  = WHEEL_SPEED_MAX;
    if (left_v  < -WHEEL_SPEED_MAX) left_v  = -WHEEL_SPEED_MAX;
    if (right_v > WHEEL_SPEED_MAX)  right_v = WHEEL_SPEED_MAX;
    if (right_v < -WHEEL_SPEED_MAX) right_v = -WHEEL_SPEED_MAX;

    // 3. 映射到物理电机
    // 注意：根据实际机械安装，可能需要调整左右轮的正负号
    // 如果发现转向方向不对，可以交换left_v和right_v，或者调整正负号

    // 前左轮 (FL) - 左侧
    Motor_Set_Speed(MOTOR_FL_ADDR, left_v);
    // 前右轮 (FR) - 右侧
    Motor_Set_Speed(MOTOR_FR_ADDR, right_v);
    // 后左轮 (RL) - 左侧
    Motor_Set_Speed(MOTOR_RL_ADDR, left_v);
    // 后右轮 (RR) - 右侧
    Motor_Set_Speed(MOTOR_RR_ADDR, right_v);
}

/**
 * @brief 直行控制
 * @param speed 前进速度 (正值前进，负值后退)
 */
void Move_Forward(int16_t speed)
{
    if (!motors_initialized) {
        Motors_Init();
    }

    if (speed > 0) {
        // 前进：所有轮子同向
        Motor_Set_Speed(MOTOR_FL_ADDR, speed);
        Motor_Set_Speed(MOTOR_FR_ADDR, speed);
        Motor_Set_Speed(MOTOR_RL_ADDR, speed);
        Motor_Set_Speed(MOTOR_RR_ADDR, speed);
    } else if (speed < 0) {
        // 后退：速度取负，但方向会自动处理
        int16_t reverse_speed = -speed;
        Motor_Set_Speed(MOTOR_FL_ADDR, -reverse_speed);
        Motor_Set_Speed(MOTOR_FR_ADDR, -reverse_speed);
        Motor_Set_Speed(MOTOR_RL_ADDR, -reverse_speed);
        Motor_Set_Speed(MOTOR_RR_ADDR, -reverse_speed);
    } else {
        // 速度为0，停止
        Motors_Stop_All();
    }
}

void Move_Backward(int16_t speed)
{
    // 后退就是负的前进
    Move_Forward(-speed);
}

/**
 * @brief 原地转向控制
 * @param rotate_speed 转向速度 (正值左转，负值右转)
 */
void Rotate_Left(int16_t rotate_speed)
{
    if (!motors_initialized) {
        Motors_Init();
    }

    // 原地左转：左侧轮子后退，右侧轮子前进
    if (rotate_speed > 0) {
        // 左转
        Motor_Set_Speed(MOTOR_FL_ADDR, -rotate_speed);
        Motor_Set_Speed(MOTOR_FR_ADDR, rotate_speed);
        Motor_Set_Speed(MOTOR_RL_ADDR, -rotate_speed);
        Motor_Set_Speed(MOTOR_RR_ADDR, rotate_speed);
    } else if (rotate_speed < 0) {
        // 右转（传入负值）
        int16_t abs_speed = -rotate_speed;
        Motor_Set_Speed(MOTOR_FL_ADDR, abs_speed);
        Motor_Set_Speed(MOTOR_FR_ADDR, -abs_speed);
        Motor_Set_Speed(MOTOR_RL_ADDR, abs_speed);
        Motor_Set_Speed(MOTOR_RR_ADDR, -abs_speed);
    } else {
        // 转向速度为0，停止
        Motors_Stop_All();
    }
}

void Rotate_Right(int16_t rotate_speed)
{
    // 右转就是负的左转
    Rotate_Left(-rotate_speed);
}

/**
 * @brief 混合转向控制 (边走边转)
 * @param linear_speed 线速度分量
 * @param rotate_speed 转向速度分量
 */
void Turn_Left(int16_t linear_speed, int16_t rotate_speed)
{
    // 直接使用差速驱动函数
    Chassis_Drive(linear_speed, rotate_speed);
}

void Turn_Right(int16_t linear_speed, int16_t rotate_speed)
{
    // 右转就是负的角速度分量
    Chassis_Drive(linear_speed, -rotate_speed);
}

/**
 * @brief 立即停止所有电机
 */
void Chassis_Stop(void)
{
    Motors_Stop_All();
}

/**
 * @brief 初始化运动控制系统（外部调用）
 */
void Motion_Control_Init(void)
{
    Motors_Init();
}

/**
 * @brief 关闭所有电机并使能
 */
void Motion_Control_Deinit(void)
{
    // 停止所有电机
    Motors_Stop_All();

    // 关闭电机使能
    Emm_V5_En_Control(MOTOR_FL_ADDR, false, false);
    Emm_V5_En_Control(MOTOR_FR_ADDR, false, false);
    Emm_V5_En_Control(MOTOR_RL_ADDR, false, false);
    Emm_V5_En_Control(MOTOR_RR_ADDR, false, false);

    motors_initialized = false;
}

/**
 * @brief 设置单个电机位置模式（可选功能）
 * @param addr 电机地址
 * @param direction 方向 (0=CW, 1=CCW)
 * @param speed 速度 (RPM)
 * @param pulses 脉冲数（位置）
 */
void Motor_Set_Position(uint8_t addr, uint8_t direction, uint16_t speed, uint32_t pulses)
{
    if (!motors_initialized) {
        Motors_Init();
    }

    // 使用位置模式控制
    // false = 相对运动，true = 绝对值运动
    Emm_V5_Pos_Control(addr, direction, speed, STEPPER_ACCELERATION,
                      pulses, false, false);
}
