#include "motor_path_find.h"

static uint8_t motor_mode = 0;
static PID_t *_pid_left;
static PID_t *_pid_right;

void Motor_PathFind_Init(PID_t *pid_left, PID_t *pid_right)
{
    _pid_left = pid_left;
    _pid_right = pid_right;

    Motor_Stop();
}

void Motor_PosPIDControl(float pos)
{
    float err = motor_mode ? -pos : pos;

    // 差速修正，保持两轮同向前进
    Motor_LeftSpeed(MOTOR_BASE + PID(_pid_left, err, 0.0f));
    Motor_RightSpeed(MOTOR_BASE + PID(_pid_right, -err, 0.0f));
}

void Motor_FixLenControl(float len)
{
    float left_len = 0;  // 左电机编码器步长总数
    float right_len = 0; // 右电机编码器步长总数
    float len_abs;       // len绝对值
    float enc;           // 编码器读数缓冲

    if (len < 0.0f)
    {
        len_abs = -len;
        Motor_Left_Toggle();
        Motor_Right_Toggle();
    }
    else
        len_abs = len;

    Motor_GetLeftEncoder();  // 清零
    Motor_GetRightEncoder(); // 清零

    // 最小速度缓冲
    Motor_LeftSpeed(MOTOR_MIN);
    Motor_RightSpeed(MOTOR_MIN);

    while (left_len < len_abs && right_len < len_abs)
    {
        enc = Motor_GetLeftRad();
        left_len += (enc > 0 ? enc : -enc) * MOTOR_ENCODER_LEN;
        enc = Motor_GetRightRad();
        right_len += (enc > 0 ? enc : -enc) * MOTOR_ENCODER_LEN;

        // 计算输出
        Motor_LeftSpeed((MOTOR_BASE - MOTOR_MIN) * (1.0f - left_len / len_abs) + MOTOR_MIN);
        Motor_RightSpeed((MOTOR_BASE - MOTOR_MIN) * (1.0f - right_len / len_abs) + MOTOR_MIN);
    }

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    if (len < 0.0f)
    {
        Motor_Left_Toggle();
        Motor_Right_Toggle();
    }
}

void Motor_TurnControl(int8_t dir, int8_t forward)
{
    Gray_Pin_t gray_pin;
    float pos = 0;

    uint8_t count = 0; // 赛博垃圾

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    if (forward)
    {
        Motor_Forward();
        Motor_FixLenControl(MOTOR_GRAY_SPACING);
    }

    gray_pin = Gray_Read();

    // 转到下一路径分支
    while (dir != 0)
    {
        if (dir < 0)
        {
            Motor_Turn_left();

            gray_pin = Gray_Read_Fast();
            while ((gray_pin & 0x03) > 0) // 判断左侧是否检测到黑线(反测保障)，防止路口有偏差
            {
                gray_pin = Gray_Read_Fast();
            }

            gray_pin = Gray_Read_Fast();
            while ((gray_pin & 0xC0) > 0 || !((gray_pin & 0x03) > 0)) // 判断左右侧是否检测到黑线
            {
                gray_pin = Gray_Read_Fast();
            }
        }
        else if (dir > 0)
        {
            Motor_Turn_right();

            gray_pin = Gray_Read_Fast();
            while ((gray_pin & 0xC0) > 0) // 判断右侧是否检测到黑线(反测保障)，防止路口有偏差
            {
                gray_pin = Gray_Read_Fast();
            }

            gray_pin = Gray_Read_Fast();
            while ((gray_pin & 0x03) > 0 || !((gray_pin & 0xC0) > 0)) // 判断左右侧是否检测到黑线
            {
                gray_pin = Gray_Read_Fast();
            }
        }

        dir = dir > 0 ? dir - 1 : dir + 1;

        // 对齐路径
        Gray_toPos(&pos, &count);
        while ((pos > 0.0f ? pos : -pos) > 0.125f)
        {
            /*
            // 此处不使用PID，如有需要，可进行优化
            Motor_LeftSpeed((MOTOR_TURN_L - MOTOR_MIN) * pos * pos + MOTOR_MIN);
            Motor_RightSpeed((MOTOR_TURN_R - MOTOR_MIN) * pos * pos + MOTOR_MIN);
            */

            if (pos > 0)
                Motor_Turn_right();
            else if (pos < 0)
                Motor_Turn_left();

            HAL_Delay(2 - 1);
            Motor_Stop();
            HAL_Delay(5 - 1);

            Gray_toPos(&pos, &count);
        }

        // 准备第二次旋转
        if (dir > 0)
        {
            Motor_Backward();
            Motor_FixLenControl(CAR_SPACING);
        }
    }

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);
}

void Motor_Forward(void)
{
    motor_mode = 0;
    Motor_Left_Forward();
    Motor_Right_Forward();
}

void Motor_Backward(void)
{
    motor_mode = 1;
    Motor_Left_Backward();
    Motor_Right_Backward();
}

void Motor_Turn_left(void)
{
    Motor_Left_Backward();
    Motor_Right_Forward();

    Motor_LeftSpeed(MOTOR_TURN_L * MOTOR_TURN_F_L + MOTOR_MIN); // 注意调整（摩擦系数）
    Motor_RightSpeed(MOTOR_TURN_R);
}

void Motor_Turn_right(void)
{
    Motor_Left_Forward();
    Motor_Right_Backward();

    Motor_RightSpeed(MOTOR_TURN_R * MOTOR_TURN_F_R + MOTOR_MIN); // 注意调整（摩擦系数）
    Motor_LeftSpeed(MOTOR_TURN_L);
}

void Motor_Stop(void)
{
    int16_t left_out, right_out;

    // 定时器计数器复位
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768);
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768);

    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    Motor_Left_Toggle();
    Motor_Right_Toggle();

    HAL_Delay(800 - 1);

    left_out = Motor_GetLeftEncoder();
    right_out = Motor_GetRightEncoder();

    while (left_out > 0 && right_out > 0)
    {
        left_out += Motor_GetLeftEncoder();
        right_out += Motor_GetRightEncoder();

        // 计算输出
        Motor_LeftSpeed((MOTOR_BASE - MOTOR_MIN) * (left_out / 1024) + MOTOR_MIN + 0.027f);
        Motor_RightSpeed((MOTOR_BASE - MOTOR_MIN) * (right_out / 1024) + MOTOR_MIN);

        HAL_Delay(30 - 1);

        Motor_LeftSpeed(0.0f);
        Motor_RightSpeed(0.0f);

        HAL_Delay(20 - 1);
    }

    Motor_Left_Toggle();
    Motor_Right_Toggle();
}
