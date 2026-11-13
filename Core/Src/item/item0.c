#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void item0(void)
{
    uint8_t P = 0;             // 位置参数，范围 0~8, 单数左，双数右
    uint8_t exit_mode = 0;     // 退出模式标志，0：未退出，1：退出
    uint8_t i;                 // 循环计数器
    Gray_Pin_t gray_pin;       // 探头信息
    float pos;                 // 质心偏移量
    uint8_t count;             // 探头计数值
    uint8_t count_old;         // 探头计数值(旧)
    PID_t pid_left, pid_right; // 电机寻路PID参数

    PID_Init(&pid_left, 0.5, 0.1, 0.05, 0.01, 0.9, 100, 10, 100);
    PID_Init(&pid_right, 0.5, 0.1, 0.05, 0.01, 0.9, 100, 10, 100);

    OLED_ShowString(16, 48, "P:0, M:0");

    // 输入停车位置，按下 WKUP 键确认
    while (!(Key_Scan() & KEY_WKUP_Scan))
    {
        if (Key_Scan() & KEY0_Scan)
        {
            P++;
            if (P > 8)
                P = 1;
        }
        if (Key_Scan() & KEY1_Scan)
        {
            P--;
            if (P > 8)
                P = 8;
        }

        OLED_ShowNum(32, 48, P, 1);
        OLED_Refresh();
    }

    // 输入停车模式，等待 5 秒确认
    LED2_ON();
    for (i = 0; i < 255; i++)
    {
        if (Key_Scan() & KEY_WKUP_Scan)
        {
            exit_mode = !exit_mode;
            OLED_ShowNum(72, 48, exit_mode, 1);
            i = 127; // 重新计数，延时 2 秒
        }
        else
        {
            HAL_Delay(16);
        }
    }
    LED2_OFF();

    LED3_ON();
    HAL_Delay(6000); // 延时启动
    LED3_OFF();

    // 主道行驶
    Motor_Forward();
    while (P > 1)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX && count == count_old)
        {
            P -= 2;
        }
        else if (count < Gray_MAX - 2)
        {
            count_old = count;
        }

        Motor_PosPIDControl(pos, &pid_left, &pid_right);
    }

    // 转向
    gray_pin = Gray_Read();
    if (P == 0)
    {
        Motor_Turn_left();
        while (gray_pin & 0xF0 && !(gray_pin & 0x0F)) // 判断gray_pin高4位是否全为0，即右侧是否检测到黑线
        {
            gray_pin = Gray_Read();
        }
    }
    else if (P == 1)
    {
        Motor_Turn_right();
        while (gray_pin & 0x0F && !(gray_pin & 0xF0)) // 判断gray_pin低4位是否全为0，即左侧是否检测到黑线
        {
            gray_pin = Gray_Read();
        }
    }

    // 前进直到离开红线
    Motor_Forward();
    while (count = 0)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos, &pid_left, &pid_right);
    }

    // 前进直到碰触黑线
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        pos = -pos; // 反转质心以躲离黑线
        Motor_PosPIDControl(pos, &pid_left, &pid_right);
    }

    // 停车5s
    Motor_Stop();

    LED3_ON();
    HAL_Delay(5000);
    LED3_OFF();

    // 回到主道
    Motor_Backward();
    Gray_toPos(&pos, &count);
    Motor_PosPIDControl(pos, &pid_left, &pid_right);
    HAL_Delay(50);
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos, &pid_left, &pid_right);
    }

    // 转向
    gray_pin = Gray_Read();
    if (P == 0)
    {
        Motor_Turn_right();
        while (gray_pin & 0x0F && !(gray_pin & 0xF0))
        {
            gray_pin = Gray_Read();
        }
    }
    else if (P == 1)
    {
        Motor_Turn_left();
        while (gray_pin & 0xF0 && !(gray_pin & 0x0F))
        {
            gray_pin = Gray_Read();
        }
    }

    // 回到主道
    Motor_Forward();
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos, &pid_left, &pid_right);
    }

    // 停车
    Motor_Stop();
}
