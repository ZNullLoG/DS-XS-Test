#include "main.h"
#include "menu.h"
#include "us.h"
#include "PID.h"
#include "ultrasonic_distance.h"
#include "bkp_data.h"
#include "motor_path_find.h"

static BackupData_t data;

extern UART_HandleTypeDef huart2;

static inline void start(void)
{
    uint8_t i;
    uint8_t bkp_ok;
    uint8_t key = 0;
    uint8_t mode = 1; // 0: 循迹测试 1: 发送数据 2: 等待接收数据
    uint64_t time = 0;
    float len;
    float speedL = 0.0f, speedR = 0.0f, pos = 0.0f;
    uint8_t count = 0;

    PID_t pid_motor_left, pid_motor_right; // 电机PID

    PID_Init(&pid_motor_left, 0.11f, 0.0f, 0.45f, 0.025f, 0.5f, 0.0f, 0.5f, -0.3f, 0.3f);
    PID_Init(&pid_motor_right, 0.11f, 0.0f, 0.45f, 0.025f, 0.5f, 0.0f, 0.5f, -0.3f, 0.3f);

    // 初始化
    Us_Init();
    OLED_Init();
    USD_Init();
    BKPSRAM_Init(&data);
    bkp_ok = BKPSRAM_Load();
    Motor_Init(&data);
    Motor_PathFind_Init(&pid_motor_left, &pid_motor_right);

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

    if (bkp_ok)
        OLED_ShowString(16, 48, "[K1]");
    else
        OLED_ShowString(16, 48, "OK!");
    OLED_Refresh();

    // Test
    key = Key_Scan();
    while (!(key & KEY_WKUP_Scan))
    {
        // 循迹
        if (key == KEY0_Scan)
        {
            BKPSRAM_Save();
            Motor_Forward();
            mode = 0;
        }
        // 校准
        else if (key == KEY1_Scan)
        {
            Motor_Forward();
            Motor_Reset();
            BKPSRAM_Save();
            mode = 1;
        }

        key = Key_Scan();

        // Pos-PID

        time = Us_Get();
        Gray_toPos(&pos, &count);

        if (mode == 0)
        {
            speedL = MOTOR_BASE + PID(&pid_motor_left, pos, 0);
            speedR = MOTOR_BASE + PID(&pid_motor_right, -pos, 0);
            Motor_LeftSpeed(speedL);
            Motor_RightSpeed(speedR);
        }
        else
        {
            if (mode == 1)
            {
                HAL_UART_Transmit(&Test, (uint8_t *)&data, sizeof(BackupData_t), 300 - 1);
                mode = 2;
            }

            if (HAL_UART_Receive(&Test, (uint8_t *)&data, sizeof(BackupData_t), 300) == HAL_OK)
                HAL_UART_Transmit(&Test, (uint8_t *)&data, sizeof(BackupData_t), 300);
        }

        OLED_ShowNum(64, 48, (uint16_t)(Us_Get() - time), 4);

        // USD
        USD_R(&len);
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

        OLED_ShowNum(64, 16, Motor_GetLeftEncoder(), 4);
        OLED_ShowNum(64, 32, Motor_GetRightEncoder(), 4);

        OLED_ShowNum(24, 0, pos * 1000, 3);
        OLED_ShowNum(64, 0, len * 10, 4);
        OLED_ShowNum(16, 16, speedL * 1000, 4);
        OLED_ShowNum(16, 32, speedR * 1000, 4);

        OLED_Refresh();
        HAL_Delay(200 - 1);
    }

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    // 进入菜单主循环
    Menu_Run();
}
