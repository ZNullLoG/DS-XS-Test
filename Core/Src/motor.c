#include "motor.h"

static float speed_ratio = 1.0f; // 电机配速比例: 右电机:左电机
#define MOTOR_RATIO_MIN (float)0.80 // 配速比下限：异常值直接截断
#define MOTOR_RATIO_MAX (float)1.25 // 配速比上限：异常值直接截断

float Motor_Init(void)
{
    int32_t sum_l = 0, sum_r = 0; // 左右轮计数累加(分段读取，避免 int16 回绕)
    int16_t d;                    // 单次读数
    uint8_t k;                    // 采样段序号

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
    Motor_Left_Forward();
    Motor_Right_Forward();
    Motor_LeftSpeed(0.55f);
    Motor_RightSpeed(0.55f);
    HAL_Delay(300 - 1);

    // 定时器计数器复位
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768);
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768);

    // 分 10 段(每段300ms)累加计数，合计 3s。
    // 不能像原来那样"跑满 3s 只读一次"：3s 的计数会超过 int16 上限(+32767)而回绕成负数，
    // speed_ratio 就永远保持 1.0，两轮配速失效(车会持续偏一边，巡线一直在纠偏)
    for (k = 0; k < 10; k++)
    {
        HAL_Delay(300 - 1);

        d = Motor_GetLeftEncoder();
        sum_l += (d > 0) ? (int32_t)d : -(int32_t)d;

        d = Motor_GetRightEncoder();
        sum_r += (d > 0) ? (int32_t)d : -(int32_t)d;
    }

    // 配速比异常(除零/编码器极性反接/读数异常)时保持1.0，并限制在合理范围内，
    // 否则右轮PWM会被放大到饱和，PID再修正也没用
    if (sum_l > 0 && sum_r > 0)
    {
        speed_ratio = (float)sum_l / (float)sum_r;

        if (speed_ratio < MOTOR_RATIO_MIN)
            speed_ratio = MOTOR_RATIO_MIN;
        else if (speed_ratio > MOTOR_RATIO_MAX)
            speed_ratio = MOTOR_RATIO_MAX;
    }

    // 停止电机
    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);

    return speed_ratio;
}

void Motor_LeftSpeed(float speed)
{
    uint16_t s;

    if (speed <= 0.0f) // 0或负值：停车
        s = 0;
    else
    {
        // 死区补偿：需要转动时不低于最小可转占空比，避免PID的小修正被死区吞掉
        if (speed < MOTOR_MIN)
            speed = MOTOR_MIN;

        if (speed > 1.0f)
            speed = 1.0f;

        s = speed * MOTOR_PWM_MAX;

        if (s > MOTOR_PWM_MAX)
            s = MOTOR_PWM_MAX;
    }

    // 设置左电机PWM(Fast)
    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_1, s);
}

void Motor_RightSpeed(float speed)
{
    uint16_t s;
    float ratio = speed_ratio;

    // 配速比保护：避免脏数据把右轮放大到饱和或清零
    if (ratio < MOTOR_RATIO_MIN)
        ratio = MOTOR_RATIO_MIN;
    else if (ratio > MOTOR_RATIO_MAX)
        ratio = MOTOR_RATIO_MAX;

    if (speed <= 0.0f) // 0或负值：停车
        s = 0;
    else
    {
        speed *= ratio;

        // 死区补偿：需要转动时不低于最小可转占空比
        if (speed < MOTOR_MIN)
            speed = MOTOR_MIN;

        if (speed > 1.0f)
            speed = 1.0f;

        s = speed * MOTOR_PWM_MAX;

        if (s > MOTOR_PWM_MAX)
            s = MOTOR_PWM_MAX;
    }

    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_2, s); // 设置右电机PWM(Fast)
}

int16_t Motor_GetLeftEncoder(void)
{
    int16_t count;
    uint32_t primask = __get_PRIMASK(); // 获取中断

    __disable_irq(); // 禁用中断

    count = __HAL_TIM_GET_COUNTER(&Encoder_ML) - 32768;
    __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768); // 读取后清零计数器(Fast)

    __set_PRIMASK(primask); // 恢复中断

    return count;
}

int16_t Motor_GetRightEncoder(void)
{
    int16_t count;
    uint32_t primask = __get_PRIMASK(); // 获取中断

    __disable_irq(); // 禁用中断

    count = __HAL_TIM_GET_COUNTER(&Encoder_MR) - 32768;
    __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768); // 读取后清零计数器(Fast)

    __set_PRIMASK(primask); // 恢复中断

    return count;
}

float Motor_GetLeftRad(void)
{
    return Motor_GetLeftEncoder() * MOTOR_ENCODER_SIZE;
}

float Motor_GetRightRad(void)
{
    return Motor_GetRightEncoder() * MOTOR_ENCODER_SIZE;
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
