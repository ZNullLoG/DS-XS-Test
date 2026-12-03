#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"
#include "ultrasonic_distance.h"
#include "us.h"

void item2(void)
{
    uint8_t P = 0;           // 车位信息：1左，2右
    float pos;               // 质心偏移量
    uint8_t count = 0;       // 探头计数值
    uint8_t i;               // 用于循环
    float usd_left;          // 超声波左测距
    float usd_right = -1.0f; // 超声波右测距

    OLED_ShowString(16, 48, "Auto /////");
    OLED_Refresh();

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    while (P == 0)
    {
        // 主道行驶
        Motor_Forward();
        Gray_toPos(&pos, &count);
        while (count < Gray_MAX)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }

        // 分叉口，超声波检查
        Motor_FixLenControl(MOTOR_GRAY_SPACING);
        Motor_Stop();
        USD_L(&usd_left);
        USD_R(&usd_right);
        USD_Start();

        i = 0;
        while (usd_right == -1.0f)
        {
            UsDelay(160);

            i++;
            if (i == 63)
                usd_right = 170.0f;
        }
        i = 0;
        while (usd_left == -1.0f && usd_right < 60.0f) // 如果右侧有车位，左侧不检查
        {
            UsDelay(160);

            i++;
            if (i == 63)
                usd_left = 170.0f;
        }

        if (usd_right >= 60.0f)
            P = 2;
        else if (usd_left >= 60.0f)
            P = 1;
    }

    // 转向
    if (P == 2)
    {
        Motor_TurnControl(1, 0);
    }
    else if (P == 1)
    {
        Motor_TurnControl(-1, 0);
    }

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
