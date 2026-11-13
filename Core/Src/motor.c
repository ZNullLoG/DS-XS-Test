#include "motor.h"

void Motor_Init(void)
{
    // 启动PWM
    HAL_TIM_PWM_Start(&PWM_Motor, TIM_CHANNEL_ALL);

    // 启动编码器
    HAL_TIM_Encoder_Start(&Encoder_ML, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&Encoder_MR, TIM_CHANNEL_ALL);

    // 更新中断
    __HAL_TIM_ENABLE_IT(&Encoder_ML, TIM_IT_UPDATE);
    __HAL_TIM_ENABLE_IT(&Encoder_MR, TIM_IT_UPDATE);

    // 定时器计数器复位
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 0);
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 0);

    // 启动定时器
    HAL_TIM_Base_Start(&Encoder_ML);
    HAL_TIM_Base_Start(&Encoder_MR);
}

void Motor_SetPWM(float pwm_left, float pwm_right)
{
    // 限制PWM范围
    if (pwm_left > 1.0f)
    {
        pwm_left = 1.0f;
    }
    else if (pwm_left < MOTOR_MIN)
    {
        pwm_left = 0.0f;
    }

    if (pwm_right > 1.0f)
    {
        pwm_right = 1.0f;
    }
    else if (pwm_right < MOTOR_MIN)
    {
        pwm_right = 0.0f;
    }

    // 设置左电机PWM
    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_1, pwm_left*MOTOR_PWM_MAX);

    // 设置右电机PWM
    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_2, pwm_right*MOTOR_PWM_MAX);
}

int16_t Motor_GetLeftEncoderCount(void)
{
    int16_t count = __HAL_TIM_GET_COUNTER(&Encoder_ML);

    if (count > 0xefff)
        count -= 0xffff; // 处理计数器反向溢出
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 0); // 读取后清零计数器
   
    return count;
}

int16_t Motor_GetRightEncoderCount(void)
{
    int16_t count = __HAL_TIM_GET_COUNTER(&Encoder_MR);

    if (count > 0xefff)
        count -= 0xffff; // 处理计数器反向溢出
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 0); // 读取后清零计数器

    return count;
}
