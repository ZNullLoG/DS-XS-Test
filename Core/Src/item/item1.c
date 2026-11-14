#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void mode1(void)
{
    uint8_t L = 0;       // 位置参数，范围 0~3
    Gray_Pin_t gray_pin; // 探头信息
    float pos;           // 质心偏移量
    uint8_t count;       // 探头计数值
    uint8_t count_old;   // 探头计数值(旧)

    OLED_ShowString(16, 48, "L:0 //////");

    // 输入停车行，按下 WKUP 键确认
    while (!(Key_Scan() & KEY_WKUP_Scan))
    {
        if (Key_Scan() & KEY0_Scan)
        {
            L++;
            if (L > 3)
                L = 1;
        }
        if (Key_Scan() & KEY1_Scan)
        {
            L--;
            if (L > 3)
                L = 3;
        }

        OLED_ShowNum(32, 48, L, 1);
        OLED_Refresh();
    }

    LED2_ON();
    HAL_Delay(6000); // 延时启动
    LED2_OFF();

    // 主道行驶
    Motor_Forward();
    while (L > 0)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX && count == count_old)
        {
            L--;
        }
        else if (count < Gray_MAX - 2)
        {
            count_old = count;
        }

        Motor_PosPIDControl(pos);
    }

    // 超声波检查
}
