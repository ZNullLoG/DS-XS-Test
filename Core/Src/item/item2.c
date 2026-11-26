#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"
#include "ultrasonic_distance.h"
#include "delay_us.h"

void item2(void)
{
    uint8_t P = 0; // 车位信息：0：无车位 1：左车位(待测) 2：右车位(已测) 3: 右车位(待测)
    float pos;     // 质心偏移量
    uint8_t count; // 探头计数值
    uint8_t i;     // 用于循环
    uint32_t t_cross;         // 穿过岔路口粗线区/后退找线的超时计时
    // float usd_left;    // 超声波左测距
    float usd_right = -1.0f; // 超声波右测距

    OLED_ShowString(16, 48, "Auto /////");
    OLED_Refresh();

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    LED2_OFF();

    // 主道行驶
    Motor_Forward();
    Motor_LeaveStartLine(); // 先驶离起跑线，避免把粗线误判为分叉口
    while (P == 0)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX)
        {
            P = 3;
            while (P != 2 && P != 0)
            {
                // 超声波检查
                /*
                USD_L(&usd_left);
                USD_L(&usd_right);
                USD_Start();

                while (usd_left == -1.0f || usd_right == -1.0f)
                {
                    DelayUs(50);
                }

                if (usd_left >= 60.0f)
                    P = 1;
                else if (usd_right > 60.0f)
                    P = 2;
                else
                    P = 0;
                */
                USD_R(&usd_right);
                USD_Start();

                i = 0;
                while (usd_right == -1.0f && i < 255)
                {
                    DelayUs(160);
                    i++;
                    if (i > 196)
                    {
                        usd_right = 60.0f;
                        Motor_LeftSpeed(0.0f);
                        Motor_RightSpeed(0.0f);
                    }
                }

                if (usd_right < 60.0f && P != 1)
                {
                    Motor_TurnControl(2, 1);
                    P = 1;
                }
                else if (usd_right < 60.0f && P == 1)
                {
                    Motor_TurnControl(2, 0);
                    Motor_Forward();
                    P = 0;
                }
                else
                {
                    Motor_Forward();
                    P = 2;
                }
            }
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

    // 转向
    if (P == 2)
    {
        Motor_TurnControl(-1, 1);
    }

    // 后退直到离开红线(线头只剩0~1个探头时直行，避免绕着线头打转)
    Motor_Backward();
    Gray_toPos(&pos, &count);
    t_cross = HAL_GetTick(); // 后退超时：防止一直压着线导致死循环
    while ((count != 0) && (HAL_GetTick() - t_cross < MOTOR_RECOVER_MS))
    {
        Gray_toPos(&pos, &count);

        if (count <= 1)
        {
            Motor_LeftSpeed(MOTOR_BASE);
            Motor_RightSpeed(MOTOR_BASE);
        }
        else
        {
            Motor_PosPIDControl(pos);
        }
    }

    // 后退一个灰度-轮胎距离
    Motor_FixLenControl(MOTOR_GRAY_SPACING);

    // 停车
    for (i = 0; i < 64; i++)
    {
        LED3_ON();
        HAL_Delay(60 - 1);
        LED3_OFF();
    }
}
