#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

void item0(void)
{
    uint8_t P = 0;            // 位置参数，范围 0~8, 单数左，双数右
    Gray_Pin_t gray_pin;      // 探头信息
    float pos;                // 质心偏移量
    uint8_t count;            // 探头计数值
    uint8_t count_old;        // 探头计数值(旧)
    uint8_t key = Key_Scan(); // 按键值

    OLED_ShowString(16, 48, "P:0 //////");
    OLED_Refresh();

    // 输入停车位置，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P++;
            if (P > 8)
                P = 1;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P--;
            if (P > 8)
                P = 8;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    LED2_ON();
    HAL_Delay(6000); // 延时启动
    LED2_OFF();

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

        Motor_PosPIDControl(pos);
    }

    // 转向
    gray_pin = Gray_Read();
    if (P == 0)
    {
        Motor_Turn_right();
        while (gray_pin & 0x0F && !(gray_pin & 0xF0)) // 判断gray_pin低4位是否全为0，即左侧是否检测到黑线
        {
            gray_pin = Gray_Read();
        }
        TODO();
    }
    else if (P == 1)
    {
        Motor_Turn_left();
        while (gray_pin & 0xF0 && !(gray_pin & 0x0F)) // 判断gray_pin高4位是否全为0，即右侧是否检测到黑线
        {
            gray_pin = Gray_Read();
        }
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

    // 停车5s
    LED3_ON();
    HAL_Delay(5000);
    LED3_OFF();

    // 回到主道
    Motor_Forward();
    Motor_FixLenControl(5.0f); // 前进5cm
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }

    // 转向
    gray_pin = Gray_Read();
    if (P == 0)
    {
        Motor_Turn_left();
        while (gray_pin & 0xF0 && !(gray_pin & 0x0F))
        {
            gray_pin = Gray_Read();
        }
    }
    else if (P == 1)
    {
        Motor_Turn_right();
        while (gray_pin & 0x0F && !(gray_pin & 0xF0))
        {
            gray_pin = Gray_Read();
        }
    }

    // 回到主道
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }

    // 停车
    Motor_Stop();
}
