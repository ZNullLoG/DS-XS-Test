#include "start.h"
#include "menu.h"
#include "PID.h"
#include "motor_path_find.h"
#include "ultrasonic_distance.h"

void start(void)
{
    PID_t pid_motor_left, pid_motor_right; // 电机PID

    PID_Init(&pid_motor_left, 2.5f, 0.0725f, 0.125f, 0.1f, 0.125f, 1.0f, MOTOR_MIN, 1.0f);
    PID_Init(&pid_motor_right, 2.5f, 0.0725f, 0.125f, 0.1f, 0.125f, 1.0f, MOTOR_MIN, 1.0f);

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
    HAL_Delay(2000);
    Motor_Init();
    Motor_PathFind_Init(&pid_motor_left, &pid_motor_right);

    // 进入菜单主循环
    Menu_Run();
}
