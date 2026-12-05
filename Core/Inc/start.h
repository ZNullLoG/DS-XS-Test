#include "main.h"
#include "menu.h"
#include "PID.h"
#include "motor_path_find.h"
#include "ultrasonic_distance.h"
#include "us.h"

#define MOTOR_SPEED_RATIO_D (int16_t)-160 // 电机配速比例: 右电机:左电机

static PID_t pid_motor_left, pid_motor_right;

static inline void start(void)
{
    uint16_t i = 0;
    uint8_t key = 0;
    uint8_t usd = 0;
    uint64_t time = 0;
    float len;
    float speed_ratio_k = 1.015f;

    PID_Init(&pid_motor_left, 0.11f, 0.0f, 0.45f, 0.0125f, 1.0f, 0.0f, 0.0f, -0.3f, 0.3f);
    PID_Init(&pid_motor_right, 0.11f, 0.0f, 0.45f, 0.0125f, 1.0f, 0.0f, 0.0f, -0.3f, 0.3f);

    // 初始化
    Us_Init();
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

    HAL_Delay(2000 - 1);
    OLED_ShowNum(16, 48, Motor_Init() * 1000, 4);
    Motor_SpeedRatio(speed_ratio_k, MOTOR_SPEED_RATIO_D);
    Motor_PathFind_Init(&pid_motor_left, &pid_motor_right);

    // Test
    float speedL = 0.0f, speedR = 0.0f, pos = 0.0f;
    uint8_t count = 0;
    key = Key_Scan();
    Motor_Forward();
    while (!(key & KEY_WKUP_Scan))
    {
        if (key == KEY0_Scan)
        {
            speed_ratio_k -= 0.005f;
            OLED_ShowNum(16, 48, Motor_SpeedRatio(speed_ratio_k, MOTOR_SPEED_RATIO_D) * 1000, 4);
        }
        else if (key == KEY1_Scan)
        {
            speed_ratio_k += 0.005f;
            OLED_ShowNum(16, 48, Motor_SpeedRatio(speed_ratio_k, MOTOR_SPEED_RATIO_D) * 1000, 4);
        }

        key = Key_Scan();

        // Pos-PID
        time = Us_Get();
        Gray_toPos(&pos, &count);

        speedL = MOTOR_BASE + PID(&pid_motor_left, pos, 0);
        speedR = MOTOR_BASE + PID(&pid_motor_right, -pos, 0);

        Motor_LeftSpeed(speedL);
        Motor_RightSpeed(speedR);

        OLED_ShowNum(64, 48, (uint16_t)(Us_Get() - time), 4);

        if (i > 2000)
        {
            // USD
            if (usd == 0)
            {
                USD_R(&len);
                usd = 1;
            }
            else
            {
                USD_L(&len);
                usd = 0;
            }
            USD_Start();

            i = 0;
            while (len == -1.0f && i < 64)
            {
                UsDelay(160);
                i++;
                if (i == 63)
                    len = 170.0f;
            }

            if (pos < 0)
            {
                pos = -pos;
                OLED_ShowChar(16, 0, '-');
            }
            else
                OLED_ShowChar(16, 0, ' ');

            if (len < 0.0f)
                OLED_ShowChar(96, 0, '!');
            else
                OLED_ShowChar(96, 0, ' ');

            OLED_ShowNum(64, 0, len * 10, 4);

            OLED_ShowNum(64, 16, Motor_GetLeftEncoder(), 4);
            OLED_ShowNum(64, 32, Motor_GetRightEncoder(), 4);

            OLED_ShowNum(24, 0, pos * 1000, 3);
            OLED_ShowNum(16, 16, speedL * 1000, 4);
            OLED_ShowNum(16, 32, speedR * 1000, 4);

            OLED_Refresh();
            i = 0;
        }

        i++;
    }

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    // 进入菜单主循环
    Menu_Run();
}
