#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

#include "start.h"

void item0(void)
{
    uint8_t P = 0;            // 位置参数，范围 0~6, 单数左，双数右
    float pos;                // 质心偏移量
    uint8_t count = 0;        // 探头计数值
    uint8_t key = Key_Scan(); // 按键值
    uint8_t i;                // 用于循环
    float left_len = 0;       // 左电机编码器步长总数
    float right_len = 0;      // 右电机编码器步长总数
    float enc;                // 编码器读数缓冲

    OLED_ShowString(16, 48, "P:0 //////");
    OLED_Refresh();

    // 输入停车位置，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P++;
            if (P > 6)
                P = 1;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P--;
            if (P > 6)
                P = 6;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    // 主道行驶
    Motor_Forward();
    while (count < Gray_MAX)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }
    while (P > 2)
    {
        // 分叉口，仅计数一次
        while (count > Gray_MAX - 2)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }
        P -= 2;

        HAL_Delay(80 - 1);

        while (count < Gray_MAX)
        {
            Gray_toPos(&pos, &count);
            Motor_PosPIDControl(pos);
        }
    };

    // 转向
    if (P == 2)
    {
        Motor_TurnControl(1, 1);
    }
    else if (P == 1)
    {
        Motor_TurnControl(-1, 1);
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

    // 停车5s
    LED3_ON();
    HAL_Delay(5000 - 1);
    LED3_OFF();

    // 回到主道
    Motor_Backward();
    Motor_FixLenControl(CAR_SPACING + 5); // 后退一个车长
    Motor_Backward();
    Motor_GetLeftEncoder();  // 清零
    Motor_GetRightEncoder(); // 清零
    Gray_toPos(&pos, &count);
    while (count < Gray_MAX - 2) // 定长控制
    {
        enc = Motor_GetLeftRad();
        left_len += (enc > 0 ? enc : -enc) * MOTOR_ENCODER_LEN;
        enc = Motor_GetRightRad();
        right_len += (enc > 0 ? enc : -enc) * MOTOR_ENCODER_LEN;

        // 计算输出（行程多的一侧减速，负反馈纠正倒车方向）
        Motor_LeftSpeed((MOTOR_BASE - MOTOR_MIN) * (1.0f - left_len / 40.0f) * 0.95f + MOTOR_MIN + MOTOR_BASE * PID(&pid_motor_left, (right_len - left_len) / 4.0f, 0.0f));
        Motor_RightSpeed((MOTOR_BASE - MOTOR_MIN) * (1.0f - right_len / 40.0f) * 0.95f + MOTOR_MIN + MOTOR_BASE * PID(&pid_motor_right, (left_len - right_len) / 4.0f, 0.0f));

        Gray_toPos(&pos, &count);
    }
    Motor_Stop();

    // 回退修正
    /*
    Motor_Forward();
    Motor_FixLenControl(MOTOR_GRAY_SPACING);
    while ((pos > 0.0f ? pos : -pos) > 0.125f)
    {
        if (pos > 0)
            Motor_Turn_right();
        else if (pos < 0)
            Motor_Turn_left();

        HAL_Delay(15 - 1);
        Motor_Stop();
        HAL_Delay(10 - 1);

        Gray_toPos(&pos, &count);
    }
    */

    // 转向
    if (P == 2)
    {
        Motor_TurnControl(-1, 1);
    }
    else if (P == 1)
    {
        Motor_TurnControl(1, 1);
    }

    // 主道行驶
    Motor_Forward();
    Gray_toPos(&pos, &count);
    i = 0;
    while (i < 8)
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);

        if (count == 0)
        {
            i++;
            HAL_Delay(5 - 1);
        }
        else
            i = 0;
    }

    // 停车
    Motor_Stop();
}
