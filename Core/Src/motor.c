#include "motor.h"

static BackupData_t *speed_pwm; // 电机速度-PWM表
static uint8_t reset = 0;       // reset模式

void Motor_Init(BackupData_t *array)
{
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

    speed_pwm = array;
}

void Motor_Reset(void)
{
    int32_t left_count;
    int32_t right_count;
    int32_t left_count_max = 0;
    int32_t right_count_max = 0;
    uint8_t i;

    reset = 1;

    // 对齐转速
    for (i = 127; i != 0; i--)
    {
        Motor_Left_Forward();
        Motor_Right_Forward();
        Motor_LeftSpeed((float)i / 196);  // 此处限制最大速度为66.7%
        Motor_RightSpeed((float)i / 196); // 此处限制最大速度为66.7%
        HAL_Delay(60 - 1);

        if (i == 127)
        {
            HAL_Delay(2000 - 1);
        }

        // 定时器计数器复位
        __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768);
        __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768);

        // 对齐转速
        HAL_Delay(1200 - 1);
        left_count = Motor_GetLeftEncoder();
        right_count = Motor_GetRightEncoder();

        if (i >= 119)
        {
            if (left_count > left_count_max)
                left_count_max = left_count;
            if (right_count > right_count_max)
                right_count_max = right_count;
        }

        speed_pwm->motor_speed_L[i] = (float)left_count / left_count_max;
        speed_pwm->motor_speed_R[i] = (float)right_count / right_count_max;
        speed_pwm->motor_pwm_L[i] = MOTOR_PWM_MAX * ((float)i / 196); // 此处限制最大速度为66.7%
        speed_pwm->motor_pwm_R[i] = MOTOR_PWM_MAX * ((float)i / 196); // 此处限制最大速度为66.7%
    }
    speed_pwm->motor_speed_L[0] = 0.0f;
    speed_pwm->motor_pwm_L[0] = 0;
    speed_pwm->motor_speed_R[0] = 0.0f;
    speed_pwm->motor_pwm_R[0] = 0;

    reset = 0;
    // 停止电机
    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);
}

// 速度->PWM 二分查表
// 128宽
// 256.5位精度输出(平均值)
uint16_t lut_search(float speed, float *speed_data, uint16_t *pwm_data)
{
    uint8_t lo = 0;
    uint8_t hi = 127;
    uint8_t mid;
    float t;

    if (speed <= speed_data[0])
        return pwm_data[0];
    if (speed >= speed_data[127])
        return pwm_data[127];

    while (hi - lo > 1)
    {
        mid = (lo + hi) >> 1;
        if (speed_data[mid] <= speed)
            lo = mid;
        else
            hi = mid;
    }

    t = (speed - speed_data[lo]) / (speed_data[hi] - speed_data[lo]);
    return (uint16_t)(pwm_data[lo] + t * ((float)pwm_data[hi] - (float)pwm_data[lo]) + 0.5f);
}

void Motor_LeftSpeed(float speed)
{
    uint16_t s;

    if (speed < MOTOR_MIN && !reset)
        s = 0;
    else if (reset)
        s = speed * MOTOR_PWM_MAX;
    else
    {
        s = lut_search(speed, speed_pwm->motor_speed_L, speed_pwm->motor_pwm_L);
    }

    if (s > MOTOR_PWM_MAX)
        s = MOTOR_PWM_MAX;

    // 设置左电机PWM(Fast)
    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_1, s);
}

void Motor_RightSpeed(float speed)
{
    uint16_t s;

    if (speed < MOTOR_MIN && !reset)
        s = 0;
    else if (reset)
        s = speed * MOTOR_PWM_MAX;
    else
    {
        s = lut_search(speed, speed_pwm->motor_speed_R, speed_pwm->motor_pwm_R);
    }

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
