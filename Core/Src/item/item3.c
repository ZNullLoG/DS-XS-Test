#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void item3(void)
{
    uint8_t P_start = 0;      // 起始车位：1~8，单数左，双数右
    uint8_t P_end = 0;        // 目标车位：1~8
    uint8_t L = 0;            // 需要经过的行数
    int8_t dir;               // 转向方向：单数左，双数右
    float pos;                // 质心偏移量
    uint8_t count;            // 探头计数值
    uint8_t i;                // 用于循环
    uint32_t t_cross;         // 穿过岔路口粗线区/后退找线的超时计时
    uint8_t key = Key_Scan(); // 按键值

    OLED_ShowString(16, 48, "Ps:0 Pe:0");
    OLED_Refresh();

    // 输入起始车位，按下 WKUP 键确认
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

    key = 0;

    // 输入目标车位，按下 WKUP 键确认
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

    // 车位号换算为路口序号：1/2 为第 1 个路口，3/4 为第 2 个，依此类推
    if (P_end >= P_start)
        L = ((P_end + 1) / 2) - ((P_start + 1) / 2);
    else
        L = ((P_start + 1) / 2) - ((P_end + 1) / 2);

    // 未选择车位，或已在目标车位
    if (P_start == 0 || P_end == 0 || P_start == P_end)
        return;

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    // 出库并驶上主道
    Motor_Forward();
    Motor_FixLenControl(MOTOR_GRAY_SPACING); // 前进10cm
    Gray_toPos(&pos, &count);
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }

    // 转向
    if (P_end >= P_start)
        dir = (P_start & 0x01) ? 1 : -1;
    else
        dir = (P_start & 0x01) ? -1 : 1;
    Motor_TurnControl(dir, 1);

    // 主道行驶
    Motor_Forward();
    i = L;
    while (i > 0)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX)
        {
            i--;
            // 必须等车完全穿过岔路口粗线区(探头<=2)才允许下一次计数
            // 原来只 HAL_Delay(15) 根本走不远，同一个岔路口会被数很多次
            t_cross = HAL_GetTick();
            while ((count > 2) && (HAL_GetTick() - t_cross < MOTOR_CROSS_MS))
            {
                Gray_toPos(&pos, &count);
                Motor_PosPIDControl(pos);
            }
        }

        Motor_PosPIDControl(pos);
    }

    // 转向进入目标车位
    if (P_end >= P_start)
        dir = (P_end & 0x01) ? 1 : -1;
    else
        dir = (P_end & 0x01) ? -1 : 1;
    Motor_TurnControl(dir, (L != 0) ? 1 : 0);

    // 停车
    for (i = 0; i < 64; i++)
    {
        LED3_ON();
        HAL_Delay(60 - 1);
        LED3_OFF();
    }
}
