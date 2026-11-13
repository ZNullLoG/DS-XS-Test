#include "start.h"

void start(void)
{
    PID_t pid_motor; // 电机PID

    // 初始化
    OLED_Init();
    Motor_Init();

    // 进入菜单主循环
    Menu_Run();
}
