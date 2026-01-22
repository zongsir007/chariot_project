#include "Chassis.h"
#include "main.h"

/*
==================================================================================
* --- 底盘控制核心代码 (最终调试稳定版) ---
*
* [坐标系标准]
* - 机器人坐标系: +x 轴指向机器人前方, +y 轴指向机器人左方, 角度和角速度逆时针为正。
*
* [电机旋转方向约定]
* - 物理事实: 前进时，右轮需CW(顺时针)，左轮需CCW(逆时针)。
* - 编码器反馈事实: 前进时，左轮编码器值增加，右轮编码器值减少。
* - 控制指令事实: 根据用户实测，dir=0为CCW, dir=1为CW。
*
* [当前代码状态]
* - 通信协议: 已修正为与电机实际行为匹配的协议。
* - 控制逻辑: 已修正电机方向指令，确保控制与物理运动一致。
* - PID参数: 已调整为较低的初始值，以防止抖动。
* - 里程计: 已采用标准化模型，逻辑清晰。
==================================================================================
*/

// --- 全局变量定义 ---
float chassis_x = 0.0f;                  // 底盘在世界坐标系下的X坐标 (cm)
float chassis_y = 0.0f;                  // 底盘在世界坐标系下的Y坐标 (cm)
float chassis_angle_rad = 0.0f;          // 底盘在世界坐标系下的姿态角 (弧度)
ChassisState chassis_state = CHASSIS_IDLE; // 底盘当前状态机状态
ChassisPIDMode chassis_pid_mode = PID_MODE_NORMAL;

// CAN中断服务程序会更新此数组
volatile int32_t g_motor_encoders[6] = {0}; // 存储四个电机最新的编码器原始值
volatile uint8_t g_motor_homing_status[6] = {0}; // 存储电机回零状态 (当前未使用)

// --- 内部静态变量 ---
static float target_x = 0.0f;           // 导航目标X坐标
static float target_y = 0.0f;           // 导航目标Y坐标
static float target_angle_rad = 0.0f;   // 导航目标姿态角
// PID误差累积项
float  error_x_sum = 0.0f, error_y_sum = 0.0f, error_ang_sum = 0.0f;
// PID微分项上次误差
static float last_error_x = 0.0f, last_error_y = 0.0f, last_error_ang = 0.0f;

// --- 内部函数声明 ---
void Chassis_Inverse_Kinematics(float wheel_vel_cmds[], float vx, float vy, float vw);
void Chassis_Set_Motor_Speeds(const float wheel_vel_cmds[]);
void Chassis_Stop_All_Motors(void);

/**
  * @brief  【新增】设置底盘位置环PID控制器模式
  * @param  mode: 要设置的模式 (PID_MODE_NORMAL 或 PID_MODE_PRECISE)
  * @retval None
  */
void Chassis_Set_PID_Mode(ChassisPIDMode mode) {
    chassis_pid_mode = mode;
}

/**
  * @brief  重置里程计和PID状态
  * @param  x:         新的世界坐标X
  * @param  y:         新的世界坐标Y
  * @param  angle_deg: 新的世界姿态角 (角度)
  * @retval None
  */
void Chassis_Reset_Odometry(float x, float y, float angle_deg) {
    chassis_x = x;
    chassis_y = y;
    // 将当前位置设为目标位置，防止立即移动
    target_x = x;
    target_y = y;
    target_angle_rad = chassis_angle_rad;
    // 通过CAN指令将所有电机内部的编码器计数器清零
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(0x01);
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(0x02);
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(0x03);
    HAL_Delay(10);
    Emm_V5_Reset_CurPos_To_Zero(0x04);
    HAL_Delay(10);
    // 清空PID历史误差
    error_x_sum = 0.0f; error_y_sum = 0.0f; error_ang_sum = 0.0f;
    last_error_x = 0.0f; last_error_y = 0.0f; last_error_ang = 0.0f;
}

/**
  * @brief  设置新的导航目标点
  * @param  new_target_x:         目标X坐标
  * @param  new_target_y:         目标Y坐标
  * @param  new_target_angle_deg: 目标姿态角 (角度)
  * @retval None
  */
void Chassis_Set_Target_Pose(float new_target_x, float new_target_y, float new_target_angle_deg) {
    target_x = new_target_x;
    target_y = new_target_y;
    target_angle_rad = new_target_angle_deg * (PI / 180.0f);
    // 每次设置新目标时，都应清空PID历史误差，避免旧任务的影响
    error_x_sum = 0.0f; error_y_sum = 0.0f; error_ang_sum = 0.0f;
    last_error_x = 0.0f; last_error_y = 0.0f; last_error_ang = 0.0f;
    // 切换状态机为运动状态
    chassis_state = CHASSIS_MOVING;
}

/**
  * @brief  停止导航任务并使电机停转
  * @retval None
  */
void Chassis_Stop_Navigation(void) {
    chassis_state = CHASSIS_IDLE;
    Chassis_Stop_All_Motors();
}

/**
  * @brief  判断是否到达目标点
  * @retval bool: true表示已在容差范围内
  */
bool Chassis_Is_Target_Reached(void) {
    float dx = target_x - chassis_x;
    float dy = target_y - chassis_y;
    float dist_error = sqrtf(dx*dx + dy*dy);
    // 将角度误差归一化到[-PI, PI]区间
    float angle_error_rad = target_angle_rad - chassis_angle_rad;
    while (angle_error_rad > PI) angle_error_rad -= 2 * PI;
    while (angle_error_rad <= -PI) angle_error_rad += 2 * PI;
    float angle_error_deg = fabsf(angle_error_rad * (180.0f / PI));
    // 当线性和角度误差都在容差范围内时，认为已到达
    return (dist_error < TARGET_TOLERANCE_XY) && (angle_error_deg < TARGET_TOLERANCE_ANG);
}

bool Chassis_Is_Target_Reached_precise(void) {
    float dx = target_x - chassis_x;
    float dy = target_y - chassis_y;
    float dist_error = sqrtf(dx*dx + dy*dy);
    // 将角度误差归一化到[-PI, PI]区间
    float angle_error_rad = target_angle_rad - chassis_angle_rad;
    while (angle_error_rad > PI) angle_error_rad -= 2 * PI;
    while (angle_error_rad <= -PI) angle_error_rad += 2 * PI;
    float angle_error_deg = fabsf(angle_error_rad * (180.0f / PI));
    // 当线性和角度误差都在容差范围内时，认为已到达
    return (dist_error < TARGET_TOLERANCE_XY_P) && (angle_error_deg < TARGET_TOLERANCE_ANG_P);
}

bool Chassis_Is_Target_Reached_single(void) {
    float dx = target_x - chassis_x;
    float dy = target_y - chassis_y;
    float dist_error = sqrtf(dx*dx + dy*dy);
    // 将角度误差归一化到[-PI, PI]区间
    float angle_error_rad = target_angle_rad - chassis_angle_rad;
    while (angle_error_rad > PI) angle_error_rad -= 2 * PI;
    while (angle_error_rad <= -PI) angle_error_rad += 2 * PI;
    float angle_error_deg = fabsf(angle_error_rad * (180.0f / PI));
    // 当线性和角度误差都在容差范围内时，认为已到达
    return (dist_error < TARGET_TOLERANCE_XY_S) && (angle_error_deg < TARGET_TOLERANCE_ANG_S);
}

/**
  * @brief  底盘核心更新任务，应在主循环中被周期性调用
  * @retval None
  */
void Chassis_Update_Task(void)
{
    // --- 1. 周期性地通过CAN总线请求四个电机的编码器数据 ---
    static uint32_t last_poll_time = 0;
    if(HAL_GetTick() - last_poll_time > 20) {
        Emm_V5_Read_Sys_Params(MOTOR_ID_FL, S_CPOS);
        Emm_V5_Read_Sys_Params(MOTOR_ID_FR, S_CPOS);
        Emm_V5_Read_Sys_Params(MOTOR_ID_BL, S_CPOS);
        Emm_V5_Read_Sys_Params(MOTOR_ID_BR, S_CPOS);
        last_poll_time = HAL_GetTick();
    }

    // --- 2. 里程计更新 (Odometry) ---
    static int32_t prev_encoder_vals[4] = {0};
    int32_t current_encoder_vals[4];
    float wheel_dist_delta[4];
    chassis_angle_rad = ((float)sReg[Yaw] / 32768.0f * 180.0f) * (PI / 180.0f);

    // 从全局变量读取由CAN中断更新的最新编码器值
    for(int i = 0; i < 4; i++) {
        current_encoder_vals[i] = g_motor_encoders[i];
    }

    // 【核心修正】使用正确的编码器单位进行换算
    for (int i = 0; i < 4; i++) {
        int32_t delta_ticks = current_encoder_vals[i] - prev_encoder_vals[i];
        wheel_dist_delta[i] = ((float)delta_ticks / ENCODER_UNITS_PER_REVOLUTION) * WHEEL_CIRCUMFERENCE;
        prev_encoder_vals[i] = current_encoder_vals[i];
    }

    // --- 3. 正运动学解算 (Forward Kinematics) ---
    // 步骤1：根据“左增右减”的实测现象，将所有轮子的位移统一为“向前为正”
    float d_fl_norm = wheel_dist_delta[0]; // 左前轮，前进为正
    float d_fr_norm = -wheel_dist_delta[1]; // 右前轮，前进为负，乘以-1变为正
    float d_bl_norm = wheel_dist_delta[2]; // 左后轮，前进为正
    float d_br_norm = -wheel_dist_delta[3]; // 右后轮，前进为负，乘以-1变为正

    // 步骤2：在统一符号的基础上，使用标准的、无歧义的正运动学公式
    float delta_x_robot = (d_fl_norm + d_fr_norm + d_bl_norm + d_br_norm) / 4.0f;
    float delta_y_robot = (-d_fl_norm + d_fr_norm + d_bl_norm - d_br_norm) / 4.0f;

    // 步骤3：将机器人坐标系下的位移，通过当前姿态角，转换到世界坐标系
    float cos_angle = cosf(chassis_angle_rad);
    float sin_angle = sinf(chassis_angle_rad);
    float delta_x_world = delta_x_robot * cos_angle - delta_y_robot * sin_angle;
    float delta_y_world = delta_x_robot * sin_angle + delta_y_robot * cos_angle;
    // 步骤4：更新底盘在世界坐标系中的位置
    chassis_x += delta_x_world;
    chassis_y += delta_y_world;

    // --- 4. 状态机判断与PID控制 ---
    if (chassis_state != CHASSIS_MOVING) {
        return; // 如果不是在移动状态，则不执行PID控制
    }

    if ((chassis_pid_mode == PID_MODE_PRECISE && Chassis_Is_Target_Reached_precise()) ||(Chassis_Is_Target_Reached() && chassis_pid_mode == PID_MODE_NORMAL)||(Chassis_Is_Target_Reached_single()&&chassis_pid_mode == PID_MODE_SINGLE)) {
        Chassis_Stop_Navigation(); // 如果已到达，停止导航
        return;
    }

    // 计算世界坐标系下的误差
    float error_x = target_x - chassis_x;
    float error_y = target_y - chassis_y;
    // 将世界坐标系误差转换到机器人坐标系，以便PID控制器使用
    float error_x_robot = error_x * cos_angle + error_y * sin_angle;
    float error_y_robot = -error_x * sin_angle + error_y * cos_angle;
    // 计算角度误差
    float error_ang = target_angle_rad - chassis_angle_rad;
    while (error_ang > PI) error_ang -= 2 * PI;
    while (error_ang <= -PI) error_ang += 2 * PI;

    float current_kp_pos, current_ki_pos, current_kd_pos;

    if (chassis_pid_mode == PID_MODE_PRECISE) {
        // 使用精确模式的PID参数
        current_kp_pos = PID_KP_POS_PRE;
        current_ki_pos = PID_KI_POS_PRE;
        current_kd_pos = PID_KD_POS_PRE;
    } else {
        // 默认使用普通模式的PID参数
        current_kp_pos = PID_KP_POS;
        current_ki_pos = PID_KI_POS;
        current_kd_pos = PID_KD_POS;
    }
    // 累加误差到积分项
    error_x_sum += error_x_robot;
    error_y_sum += error_y_robot;
    error_ang_sum += error_ang;

    // 积分抗饱和处理，防止积分项过度累积导致系统不稳定
    if(error_x_sum > PID_INTEGRAL_LIMIT_POS) error_x_sum = PID_INTEGRAL_LIMIT_POS;
    if(error_x_sum < -PID_INTEGRAL_LIMIT_POS) error_x_sum = -PID_INTEGRAL_LIMIT_POS;
    if(error_y_sum > PID_INTEGRAL_LIMIT_POS) error_y_sum = PID_INTEGRAL_LIMIT_POS;
    if(error_y_sum < -PID_INTEGRAL_LIMIT_POS) error_y_sum = -PID_INTEGRAL_LIMIT_POS;
    if(error_ang_sum > PID_INTEGRAL_LIMIT_ANG) error_ang_sum = PID_INTEGRAL_LIMIT_ANG;
    if(error_ang_sum < -PID_INTEGRAL_LIMIT_ANG) error_ang_sum = -PID_INTEGRAL_LIMIT_ANG;

    // PID核心计算，输出期望的机器人速度
    float vel_forward_cmd = current_kp_pos * error_x_robot + current_ki_pos * error_x_sum + current_kd_pos * (error_x_robot - last_error_x);
    float vel_left_cmd    = current_kp_pos * error_y_robot + current_ki_pos * error_y_sum + current_kd_pos * (error_y_robot - last_error_y);
    float vel_ang_rad_cmd = PID_KP_ANG * error_ang     + PID_KI_ANG * error_ang_sum + PID_KD_ANG * (error_ang - last_error_ang);

    // 保存本次误差，用于下次微分计算
    last_error_x = error_x_robot;
    last_error_y = error_y_robot;
    last_error_ang = error_ang;

    //if (fabsf(vel_forward_cmd) < MIN_START_VEL && chassis_pid_mode == PID_MODE_PRECISE) vel_forward_cmd = MIN_START_VEL;
    // 对PID输出的速度进行限幅，防止超出物理极限
    float total_speed_xy = sqrtf(vel_forward_cmd*vel_forward_cmd + vel_left_cmd*vel_left_cmd);
    if (total_speed_xy > MAX_SPEED_XY) {
        float ratio = MAX_SPEED_XY / total_speed_xy;
        vel_forward_cmd *= ratio;
        vel_left_cmd *= ratio;
    }
    float vel_ang_deg_cmd = vel_ang_rad_cmd * (180.0f / PI);
    if (fabsf(vel_ang_deg_cmd) > MAX_SPEED_ANG) {
        vel_ang_deg_cmd = (vel_ang_deg_cmd > 0 ? 1.0f : -1.0f) * MAX_SPEED_ANG;
    }

    // 将最终计算出的速度指令发送给底层运动函数
    Chassis_Motion_Control(vel_forward_cmd, vel_left_cmd, vel_ang_deg_cmd);
}

/**
  * @brief  运动控制顶层函数，调用逆运动学和电机速度设置
  * @param  vel_forward: 机器人前进速度 (cm/s)
  * @param  vel_left:    机器人向左速度 (cm/s)
  * @param  vel_ang:     机器人逆时针旋转角速度 (度/s)
  * @retval None
  */
void Chassis_Motion_Control(float vel_forward, float vel_left, float vel_ang) {
    float wheel_vel_cmds[4]; // 存储四个轮子的目标线速度
    float vel_ang_rad = vel_ang * (PI / 180.0f);
    Chassis_Inverse_Kinematics(wheel_vel_cmds, vel_forward, vel_left, vel_ang_rad);
    Chassis_Set_Motor_Speeds(wheel_vel_cmds);
}

/**
  * @brief  逆运动学解算 (Inverse Kinematics)
  * @param  wheel_vel_cmds: [输出] 存放四个轮子目标线速度(cm/s)的数组 (FL,FR,BL,BR)
  * @param  vx:             机器人前进速度 (cm/s)
  * @param  vy:             机器人向左速度 (cm/s)
  * @param  vw_rad:         机器人逆时针旋转角速度 (rad/s)
  * @retval None
  */
void Chassis_Inverse_Kinematics(float wheel_vel_cmds[], float vx, float vy, float vw_rad) {
    const float L = (CHASSIS_WIDTH + CHASSIS_LENGTH) / 2.0f;
    // 标准X型麦轮逆运动学模型
    wheel_vel_cmds[0] = vx - vy - L * vw_rad; // FL
    wheel_vel_cmds[1] = vx + vy + L * vw_rad; // FR
    wheel_vel_cmds[2] = vx + vy - L * vw_rad; // BL
    wheel_vel_cmds[3] = vx - vy + L * vw_rad; // BR
}

/**
  * @brief  设置四个电机的转速和方向
  * @param  wheel_vel_cmds: 包含四个轮子目标线速度(cm/s)的数组
  * @retval None
  */
void Chassis_Set_Motor_Speeds(const float wheel_vel_cmds[]) {
    const uint8_t motor_ids[] = {MOTOR_ID_FL, MOTOR_ID_FR, MOTOR_ID_BL, MOTOR_ID_BR};
    const float CM_S_TO_RPM_RATIO = 60.0f / WHEEL_CIRCUMFERENCE;
    HAL_Delay(10);
    for(int i=0; i<4; i++) {
        float target_linear_vel = wheel_vel_cmds[i];
        // 将线速度(cm/s)转换为电机转速(RPM)
        uint16_t vel_cmd_rpm = (uint16_t)(fabsf(target_linear_vel) * CM_S_TO_RPM_RATIO);
        uint8_t dir_cmd;
        uint8_t motor_id = motor_ids[i];

        // --- 【最终修正】恢复为用户实测有效的方向逻辑 ---
        // 用户观察到的事实：dir=0 为 CCW, dir=1 为 CW
        if (motor_id == MOTOR_ID_FL || motor_id == MOTOR_ID_BL) {
            // 左侧电机: “前进”需要CCW
            dir_cmd = (target_linear_vel >= 0) ? 0 : 1;
        } else { // 右侧电机: “前进”需要CW
            dir_cmd = (target_linear_vel >= 0) ? 1 : 0;
        }
        // 发送速度控制指令，并设置同步标志位为true
        Emm_V5_Vel_Control(motor_id, dir_cmd, vel_cmd_rpm, CHASSIS_ACCELERATION, true);
        HAL_Delay(10); // 短延时确保CAN消息发送间隔
    }
    // 发送同步运动指令，让所有电机同时开始转动
    Emm_V5_Synchronous_motion(0x00);
    HAL_Delay(10);
}

/**
  * @brief  使用驱动器自带的紧急停止指令来停止所有电机
  * @retval None
  */
void Chassis_Stop_All_Motors(void) {
    HAL_Delay(2);
    const uint8_t motor_ids[] = {MOTOR_ID_FL, MOTOR_ID_FR, MOTOR_ID_BL, MOTOR_ID_BR};
    for(int i=0; i<4; i++) {
        // 发送立即停止指令，并设置同步标志位为true
        Emm_V5_Stop_Now(motor_ids[i], true);
        HAL_Delay(2);
    }
    // 发送同步指令，让所有电机同时执行停止
    Emm_V5_Synchronous_motion(0x00);
}

void Chassis_Over_Off(void)
{
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_FL,0,500,200,20000,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_BL,0,500,200,20000,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_FR,1,500,200,20000,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_BR,1,500,200,20000,0,1);
    HAL_Delay(2);
    Emm_V5_Synchronous_motion(0x00);
    HAL_Delay(2);
    HAL_Delay(1500);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_FL,0,500,200,3200,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_BL,0,500,200,3200,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_FR,1,500,200,3200,0,1);
    HAL_Delay(2);
    Emm_V5_Pos_Control(MOTOR_ID_BR,1,500,200,3200,0,1);
    HAL_Delay(2);
    Emm_V5_Synchronous_motion(0x00);
    HAL_Delay(2);

}

void Chassis_Correction(float dx, float dy, float d_theta)
{
    // --- 第1步: 将角度偏差从“度”转换为“弧度” ---
    // 逆运动学公式中需要使用弧度制进行计算。
    float d_theta_rad = d_theta * (PI / 180.0f);

    // --- 第2步: 应用逆运动学，计算每个轮子需要行进的距离(cm) ---
    // 这个公式与速度模式下的逆运动学(Chassis_Inverse_Kinematics)结构完全相同，
    // 只是输入从速度(vx, vy, vw)变为了位移(dx, dy, d_theta)。
    const float L = (CHASSIS_WIDTH + CHASSIS_LENGTH) / 2.0f;
    float wheel_dist_delta[4];
    wheel_dist_delta[0] = dx - dy - L * d_theta_rad; // 左前轮 (FL)
    wheel_dist_delta[1] = dx + dy + L * d_theta_rad; // 右前轮 (FR)
    wheel_dist_delta[2] = dx + dy - L * d_theta_rad; // 左后轮 (BL)
    wheel_dist_delta[3] = dx - dy + L * d_theta_rad; // 右后轮 (BR)

    // --- 第3步: 将轮子位移(cm)转换为电机控制所需的脉冲数(clk) ---
    // 这是实现位置控制最关键的换算。
    // 1. 电机转一圈，编码器输出 3200 个脉冲 (ENCODER_UNITS_PER_REVOLUTION)。
    // 2. 轮子转一圈，前进一个周长的距离 (WHEEL_CIRCUMFERENCE)。
    // 3. 因此，我们可以计算出每前进1厘米需要多少个脉冲。
    const float PULSES_PER_CM = 3200 / WHEEL_CIRCUMFERENCE;
    uint32_t wheel_pulses[4];
    for (int i = 0; i < 4; i++) {
        // 脉冲数必须是正整数，所以使用绝对值。方向由另一个参数控制。
        wheel_pulses[i] = (uint32_t)(fabsf(wheel_dist_delta[i]) * PULSES_PER_CM);
    }

    // --- 第4步: 确定每个电机的旋转方向，并发送位置控制指令 ---
    const uint8_t motor_ids[] = {MOTOR_ID_FL, MOTOR_ID_FR, MOTOR_ID_BL, MOTOR_ID_BR};
    uint8_t dir_cmd;
    //HAL_Delay(2);
    // 根据 Chassis_Set_Motor_Speeds 函数中已验证的方向逻辑来设定dir_cmd
    // 左轮 (FL, BL): 正向位移 -> CCW (dir=0)
    // 右轮 (FR, BR): 正向位移 -> CW (dir=1)

    // 左前轮 (FL)
    dir_cmd = (wheel_dist_delta[0] >= 0) ? 0 : 1;
    // 使用相对位置模式(raF=false)，并开启同步标志(snF=true)
    Emm_V5_Pos_Control(motor_ids[0], dir_cmd, CORRECTION_SPEED_RPM, CORRECTION_ACCEL, wheel_pulses[0], false, true);
    HAL_Delay(2);

    // 右前轮 (FR)
    dir_cmd = (wheel_dist_delta[1] >= 0) ? 1 : 0;
    Emm_V5_Pos_Control(motor_ids[1], dir_cmd, CORRECTION_SPEED_RPM, CORRECTION_ACCEL, wheel_pulses[1], false, true);
    HAL_Delay(2);

    // 左后轮 (BL)
    dir_cmd = (wheel_dist_delta[2] >= 0) ? 0 : 1;
    Emm_V5_Pos_Control(motor_ids[2], dir_cmd, CORRECTION_SPEED_RPM, CORRECTION_ACCEL, wheel_pulses[2], false, true);
    HAL_Delay(2);

    // 右后轮 (BR)
    dir_cmd = (wheel_dist_delta[3] >= 0) ? 1 : 0;
    Emm_V5_Pos_Control(motor_ids[3], dir_cmd, CORRECTION_SPEED_RPM, CORRECTION_ACCEL, wheel_pulses[3], false, true);
    HAL_Delay(2);

    // --- 第5步: 发送同步运动指令 ---
    // 此指令会触发所有设定了同步标志(snF=true)的电机同时开始执行它们收到的位置指令。
    Emm_V5_Synchronous_motion(0x00);
    HAL_Delay(10);
}