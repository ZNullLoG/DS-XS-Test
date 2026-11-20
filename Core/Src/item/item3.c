#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void item3(void)
{
    uint8_t P_start = 0;      // 起始位
    uint8_t P_end = 0;        // 终止位
    int8_t P;                 // 车位信息：0：无车位 1：左车位 2：右车位
    float pos;                // 质心偏移量
    uint8_t count;            // 探头计数值
    uint8_t count_old;        // 探头计数值(旧)
    uint8_t i;                // 用于循环
    uint8_t key = Key_Scan(); // 按键值

    OLED_ShowString(16, 32, "Auto Reset");
    OLED_ShowString(16, 32, "Ps:0 Pe:0");
    OLED_Refresh();

    // 输入车起始位置，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P_start++;
            if (P_start > 8)
                P_start = 1;
            OLED_ShowNum(40, 48, P_start, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P_start--;
            if (P_start > 8)
                P_start = 8;
            OLED_ShowNum(40, 48, P_start, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P_end++;
            if (P_end > 8)
                P_end = 1;
            OLED_ShowNum(80, 48, P_end, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P_end--;
            if (P_end > 8)
                P_end = 8;
            OLED_ShowNum(80, 48, P_end, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    P = P_end - P_start;
    P = P > 0 ? P : -P;

    Gray_toPos(&pos, &count);

    if (P <= 1)
    {
        Motor_Forward();
        Motor_FixLenControl(10.0f); // 前进10cm
        while (count < Gray_MAX)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }

        HAL_Delay(16-1);

        while (count > Gray_MAX)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }

        HAL_Delay(16-1);

        while (count != 0)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }

        Motor_FixLenControl(10.0f); // 前进10cm
    }

    // 回到主道
    Motor_Forward();
    Motor_FixLenControl(10.0f); // 前进10cm
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }

    // 转向
    // 目前为右转优先，可修改，但无必要
    Motor_TurnControl(1, 1);

    while (P == 0)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX && count == count_old)
        {
        }
        else if (count < Gray_MAX - 2)
        {
            count_old = count;
        }

        Motor_PosPIDControl(pos);
    }

    // 转向
    if (P == 1)
    {
        Motor_TurnControl(1, 1);
    }
    else if (P == 2)
    {
        Motor_TurnControl(-1, 1);
    }

    // 后退直到离开红线
    Motor_Backward();
    while (count == 0)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }

    // 后退5cm
    Motor_FixLenControl(5.0f);

    // 停车
    for (i = 0; i < 64; i++)
    {
        LED3_ON();
        HAL_Delay(60 - 1);
        LED3_OFF();
    }
}
