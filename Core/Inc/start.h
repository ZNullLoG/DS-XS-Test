#define FIX_GRAY

#include "main.h"
#include "menu.h"
#include "PID.h"
#include "motor_path_find.h"
#include "ultrasonic_distance.h"

static inline void start(void)
{
    uint8_t key = 0;
    uint8_t mode = 0;
    PID_t pid_motor_left, pid_motor_right; // 电机PID

    // kp=0.45: pos=1时差速修正0.45(再被±0.3限幅)，保证有真正的纠偏能力
    // kd 已按采样周期归一化(单位: 速度/误差/秒)，ki 暂不开积分
    // min_err 取半个探头量化步长(1/14/2≈0.035)，过滤传感器一位抖动
    PID_Init(&pid_motor_left, 0.32f, 0.0f, 0.008f, 0.035f, 0.30f, 0.30f, -0.3f, 0.3f);
    PID_Init(&pid_motor_right, 0.32f, 0.0f, 0.008f, 0.035f, 0.30f, 0.30f, -0.3f, 0.3f);

    // 初始化
    OLED_Init();
    USD_Init();

    // 等待初始化电机
    while (!(Key_Scan() & KEY_WKUP_Scan))
    {
        OLED_ShowString(0, 8, "[WKUP] start");
        OLED_ShowString(0, 32, "Watch out for");
        OLED_ShowString(16, 48, "the motor!");
        OLED_Refresh();
    }
    OLED_Clear();
    OLED_Refresh();

    HAL_Delay(2000);
    OLED_ShowNum(16, 48, Motor_Init() * 1000, 4);
    Motor_PathFind_Init(&pid_motor_left, &pid_motor_right);

    // Test
    float speedL = 0.0f, speedR = 0.0f, pos = 0.0f;
    uint8_t count = 0;
    key = Key_Scan();
    while (!(key & KEY_WKUP_Scan))
    {
        if (key == KEY0_Scan)
        {
            Motor_Forward();
            mode = 0;
        }
        else if (key == KEY1_Scan)
        {
            Motor_Turn_left();
            mode = 1;
        }

        key = Key_Scan();
        Gray_toPos(&pos, &count);

        if (mode == 0)
        {
            speedL = MOTOR_BASE + PID(&pid_motor_left, pos, 0);
            speedR = MOTOR_BASE + PID(&pid_motor_right, -pos, 0);
        }
        else
        {
            speedL = MOTOR_TURN_L;
            speedR = MOTOR_TURN_R;
        }

        Motor_LeftSpeed(speedL);
        Motor_RightSpeed(speedR);
        if (pos < 0)
        {
            pos = -pos;
            OLED_ShowChar(16, 0, '-');
        }
        else
            OLED_ShowChar(16, 0, ' ');

        HAL_Delay(10 - 1);

        OLED_ShowNum(64, 16, Motor_GetLeftEncoder(), 3);
        OLED_ShowNum(64, 32, Motor_GetRightEncoder(), 3);

        OLED_ShowNum(24, 0, pos * 1000, 3);
        OLED_ShowNum(16, 16, speedL * 1000, 4);
        OLED_ShowNum(16, 32, speedR * 1000, 4);
        OLED_Refresh();
        HAL_Delay(10 - 1);
    }

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    // 进入菜单主循环
    Menu_Run();
}
