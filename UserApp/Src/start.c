#include "Start.h"
#include "Door.h"
// 微秒级延时 (适配 STM32F4 168MHz)
static void delay_us(uint32_t us)
{
    uint32_t i = us * 42;
    while(i--);
}

// 测距底层驱动
// 返回: 距离(cm)，如果超时或未连接返回 999
float Get_Distance(GPIO_TypeDef* Trig_Port, uint16_t Trig_Pin, GPIO_TypeDef* Echo_Port, uint16_t Echo_Pin)
{
    uint32_t local_time = 0;

    // 1. 发送触发信号 (Trig 拉高至少 10us)
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_SET);
    delay_us(15);
    HAL_GPIO_WritePin(Trig_Port, Trig_Pin, GPIO_PIN_RESET);

    // 2. 等待 Echo 变高 (超时退出，防止死机)
    uint32_t timeout = 100000;
    while(HAL_GPIO_ReadPin(Echo_Port, Echo_Pin) == GPIO_PIN_RESET)
    {
        timeout--;
        if(timeout == 0) return 999.0; // 超时未检测到传感器
    }

    // 3. 测量 Echo 高电平持续时间
    timeout = 100000;
    while(HAL_GPIO_ReadPin(Echo_Port, Echo_Pin) == GPIO_PIN_SET)
    {
        local_time++;
        delay_us(1); // 约 1us 计数
        if(local_time > 50000) break; // 超时强制退出
    }

    // 4. 换算距离: 距离 = 时间 / 58
    return (float)local_time / 58.0f;
}

// 启动检测主逻辑
void Start_Check(void)
{
    float dist_1 = 0; // 超声波1距离
    float dist_2 = 0; // 超声波2距离

    // 可以在这里加一行代码点亮一个LED，表示"等待启动中"

    while(1)
    {
        // 读取两个传感器的距离
        dist_1 = Get_Distance(US_L_TRIG_PORT, US_L_TRIG_PIN, US_L_ECHO_PORT, US_L_ECHO_PIN);
        HAL_Delay(15); // 稍微错开测量时间，防止声波互相干扰
        dist_2 = Get_Distance(US_R_TRIG_PORT, US_R_TRIG_PIN, US_R_ECHO_PORT, US_R_ECHO_PIN);

        // 判定条件：两侧距离均 <= 100cm (且传感器正常工作)
        if(dist_1 <= START_DISTANCE && dist_2 <= START_DISTANCE && dist_1 > 0.1 && dist_2 > 0.1)
        {
        	HAL_Delay(100);
        	if(dist_1 <= START_DISTANCE && dist_2 <= START_DISTANCE && dist_1 > 0.1 && dist_2 > 0.1)// 延时防抖，确保不是误触
        	{
        		 Door_Open();   //挡板打开
        		                // 蜂鸣器可以叫一声提示 (如果有)

        		 HAL_Delay(500);  //确保门打开
        	}
            break; // 跳出死循环，Start_Check 函数结束，main 函数继续往下跑
        }

        HAL_Delay(50); // 每 50ms 检测一次
    }
}
