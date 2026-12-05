#include "motor.h"

static float speed_ratio_k = 1.0f; // 电机配速比例: 右电机:左电机
static int16_t speed_ratio_b = 0;  // 电机配速偏移: 右电机:左电机

float Motor_Init(void)
{
    int32_t left_count;
    int32_t right_count;
    uint8_t i;

    // 启动PWM
    HAL_TIM_PWM_Start(&PWM_Motor, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&PWM_Motor, TIM_CHANNEL_2);

    // 配置定时器为编码器
    HAL_TIM_Encoder_Start(&Encoder_ML, TIM_CHANNEL_1);
    HAL_TIM_Encoder_Start(&Encoder_ML, TIM_CHANNEL_2);
    HAL_TIM_Encoder_Start(&Encoder_MR, TIM_CHANNEL_1);
    HAL_TIM_Encoder_Start(&Encoder_MR, TIM_CHANNEL_2);

    // 更新中断
    // __HAL_TIM_ENABLE_IT(&Encoder_ML, TIM_IT_UPDATE);
    // __HAL_TIM_ENABLE_IT(&Encoder_MR, TIM_IT_UPDATE);

    // 启动定时器
    HAL_TIM_Base_Start(&Encoder_ML);
    HAL_TIM_Base_Start(&Encoder_MR);

    // 对齐转速
    for (i = 0; i < 1; i++)
    {
        Motor_Left_Forward();
        Motor_Right_Forward();
        Motor_LeftSpeed(0.5f);
        Motor_RightSpeed(0.5f);
        HAL_Delay(300 - 1);

        // 定时器计数器复位
        __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768);
        __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768);

        // 对齐转速
        HAL_Delay(3000 - 1);
        left_count = Motor_GetLeftEncoder();
        right_count = Motor_GetRightEncoder();

        // 停止电机
        Motor_LeftSpeed(0.0f);
        Motor_RightSpeed(0.0f);

        if (left_count == 0.0f || right_count == 0.0f)
        {
            return 0.0f;
        }

        if (left_count < 0.0f)
            left_count = -left_count;
        if (right_count < 0.0f)
            right_count = -right_count;

        speed_ratio_k *= (float)left_count / (float)right_count;
    }

    return speed_ratio_k;
}

void Motor_LeftSpeed(float speed)
{
    uint16_t s;

    if (speed < MOTOR_MIN / 2)
        s = 0;
    else if (speed < MOTOR_MIN)
        s = MOTOR_MIN * MOTOR_PWM_MAX;
    else
        s = speed * MOTOR_PWM_MAX;

    if (s > MOTOR_PWM_MAX)
        s = MOTOR_PWM_MAX;

    // 设置左电机PWM(Fast)
    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_1, s);
}

void Motor_RightSpeed(float speed)
{
    uint16_t s;

    if (speed < MOTOR_MIN / 2)
        s = 0;
    else if (speed < MOTOR_MIN)
        s = MOTOR_MIN * MOTOR_PWM_MAX;
    else
        s = speed * speed_ratio_k * MOTOR_PWM_MAX + speed_ratio_b;

    if (s > MOTOR_PWM_MAX)
        s = MOTOR_PWM_MAX;

    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_2, s); // 设置右电机PWM(Fast)
}

int16_t Motor_GetLeftEncoder(void)
{
    int16_t count;

    count = __HAL_TIM_GET_COUNTER(&Encoder_ML) - 32768;
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768); // 读取后清零计数器(Fast)

    return count;
}

int16_t Motor_GetRightEncoder(void)
{
    int16_t count;

    count = __HAL_TIM_GET_COUNTER(&Encoder_MR) - 32768;
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768); // 读取后清零计数器(Fast)

    return count;
}

float Motor_GetLeftRad(void)
{
    return Motor_GetLeftEncoder() * Pi2 / MOTOR_ENCODER_VAL;
}

float Motor_GetRightRad(void)
{
    return Motor_GetRightEncoder() * Pi2 / MOTOR_ENCODER_VAL;
}

void Motor_LeftControl(float rad)
{
    float current_rad = 0; // 电机当前步长总数

    Motor_GetLeftEncoder(); // 清零

    do
    {
        Motor_LeftSpeed((rad - current_rad) / rad);
        current_rad += Motor_GetLeftRad();
    } while (current_rad < rad);

    Motor_LeftSpeed(0.0f);
}

void Motor_RightControl(float rad)
{
    float current_rad = 0; // 电机当前步长总数

    Motor_GetRightEncoder(); // 清零

    do
    {
        Motor_RightSpeed((rad - current_rad) / rad);
        current_rad += Motor_GetRightRad();
    } while (current_rad < rad);

    Motor_RightSpeed(0.0f);
}

float Motor_SpeedRatio(float ratio_k, int16_t ratio_b)
{
    if (ratio_k > 0.0f)
        speed_ratio_k = ratio_k;

    speed_ratio_b = ratio_b;

    return speed_ratio_k;
}
