#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void item3(void)
{
    uint8_t P_start = 0;      // 起始车位：1~6，单数左，双数右
    uint8_t P_end = 0;        // 目标车位：1~6
    uint8_t L = 0;            // 需要经过的行数
    int8_t dir;               // 转向方向：单数左，双数右
    float pos;                // 质心偏移量
    uint8_t count = 0;        // 探头计数值
    uint8_t i;                // 用于循环
    uint8_t key = Key_Scan(); // 按键值

    OLED_ShowString(16, 48, "Ps:0 Pe:0");
    OLED_Refresh();

    // 输入起始车位，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P_start++; // 起始车位：1~6，单数左，双数右
            if (P_start > 6)
                P_start = 1;
            OLED_ShowNum(40, 48, P_start, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P_start--;
            if (P_start < 1)
                P_start = 6;
            OLED_ShowNum(40, 48, P_start, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    key = 0;

    // 输入目标车位，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P_end++; // 目标车位：1~6
            if (P_end > 6)
                P_end = 1;
            OLED_ShowNum(80, 48, P_end, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P_end--;
            if (P_end < 1)
                P_end = 6;
            OLED_ShowNum(80, 48, P_end, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    // 车位号换算为行号
    if (P_end >= P_start)
        L = ((P_end + 1) / 2) - ((P_start + 1) / 2);
    else
        L = ((P_start + 1) / 2) - ((P_end + 1) / 2);

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    // 出库
    Motor_Backward();
    Motor_FixLenControl(CAR_SPACING + 5); // 后退一个车长
    Gray_toPos(&pos, &count);
    Motor_PosPIDControl(0.0f);
    while (count < Gray_MAX - 2)
    {
        Gray_toPos(&pos, &count);
    }

    // 回退修正
    Motor_Forward();
    Motor_FixLenControl(MOTOR_GRAY_SPACING);
    while ((pos > 0.0f ? pos : -pos) > 0.25f)
    {
        if (pos > 0)
            Motor_Turn_right();
        else if (pos < 0)
            Motor_Turn_left();

        HAL_Delay(2 - 1);
        Motor_Stop();
        HAL_Delay(5 - 1);

        Gray_toPos(&pos, &count);
    }

    // 转向
    if (P_end >= P_start)
        dir = (P_start & 0x01) ? 1 : -1;
    else
        dir = (P_start & 0x01) ? -1 : 1;
    Motor_TurnControl(dir, 0);

    // 主道行驶
    Motor_Forward();
    Gray_toPos(&pos, &count);
    if (L > 0)
    {
        while (count < Gray_MAX)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }

        i = L + 1;
        while (i > 1)
        {
            // 分叉口，仅计数一次
            i--;
            while (count > Gray_MAX - 2)
            {
                Gray_toPos(&pos, &count);
                Motor_PosPIDControl(pos);
            }

            HAL_Delay(80 - 1);

            while (count < Gray_MAX)
            {
                Gray_toPos(&pos, &count);
                Motor_PosPIDControl(pos);
            }
        }
    }

    // 转向进入目标车位
    if (P_end >= P_start)
        dir = (P_end & 0x01) ? -1 : 1;
    else
        dir = (P_end & 0x01) ? 1 : -1;
    Motor_TurnControl(dir, (L != 0) ? 1 : 0);

    // 前进直到离开红线
    i = 0;
    Motor_Forward();
    Gray_toPos(&pos, &count);
    while (i < 32)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);

        if (count == 0)
        {
            i++;
            HAL_Delay(0);
        }
        else
        {
            i = 0;
        }
    }

    // 前进一个车长
    Motor_FixLenControl(CAR_SPACING);

    // 停车
    for (i = 0; i < 16; i++)
    {
        LED3_ON();
        HAL_Delay(200 - 1);
        LED3_OFF();
        HAL_Delay(200 - 1);
    }
}
