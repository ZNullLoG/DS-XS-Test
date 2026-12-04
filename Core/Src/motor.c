#include "motor.h"

static float speed_ratio = 1.0f; // 电机配速比例: 右电机:左电机

// 闭环速度控制参数
#define MOTOR_SPEED_ALPHA (float)0.1f       // 测速低通系数(1ms周期)
#define MOTOR_CAL_MEASURE_MS (uint16_t)1000 // 每点测量时间(ms)

static float speed_ratio_k = 0.0f;     // 占空比/速度斜率, 同时作为P增益
static float speed_ratio_d = 0.0f;     // 死区占空比
static float speed_max = 0.0f;         // 最大速度(计数/秒)
static uint8_t speed_loop_enabled = 0; // 标定完成后启用

// 每轮闭环状态(0=左 1=右)
typedef struct
{
    TIM_HandleTypeDef *enc; // 编码器定时器
    uint32_t pwm_ch;        // PWM通道
    GPIO_TypeDef *dir_port; // 方向引脚端口
    uint16_t dir_a;         // 方向引脚A
    uint16_t dir_b;         // 方向引脚B
    volatile float target;  // 目标速度指令
    volatile float speed;   // 实测速度(计数/秒)
    volatile int32_t total; // 主循环已读走的计数累计
    int32_t last;           // 速度环上次总计数
} Motor_Loop_t;

static Motor_Loop_t motor[2] =
    {
        {&Encoder_ML, TIM_CHANNEL_1, ML_Out1_GPIO_Port, ML_Out1_Pin, ML_Out2_Pin},
        {&Encoder_MR, TIM_CHANNEL_2, MR_Out1_GPIO_Port, MR_Out1_Pin, MR_Out2_Pin}};

// 两方向脚同电平表示刹车/滑行
static uint8_t Motor_IsBrake(const Motor_Loop_t *m)
{
    uint16_t pins = m->dir_a | m->dir_b;
    uint16_t odr = m->dir_port->ODR & pins;

    return (odr == 0u) || (odr == pins);
}

// 写单路PWM占空比
static void Motor_SetDuty(uint8_t i, float duty)
{
    if (!(duty > 0.0f))
        duty = 0.0f;
    else if (duty > 1.0f)
        duty = 1.0f;

    __HAL_TIM_SET_COMPARE(&PWM_Motor, motor[i].pwm_ch, (uint16_t)(duty * MOTOR_PWM_MAX + 0.5f));
}

float Motor_Init(void)
{
    int32_t left_count;
    int32_t right_count;
    int32_t first_left = 0;
    int32_t first_right = 0;
    float cal_speed[2];
    float cal_cmd[2];
    float dv;
    float k, d, vmax;
    uint8_t i;

    // 速度模型默认值(标定失败时回退)
    speed_max = 3000.0f;                            // 最大速度(计数/秒)
    speed_ratio_k = (1.0f - MOTOR_MIN) / speed_max; // 占空比/速度斜率, 同时作为P增益
    speed_ratio_d = MOTOR_MIN;                      // 死区占空比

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

    // 两点测速标定
    cal_cmd[0] = MOTOR_MIN + (1.0f - MOTOR_MIN) * 0.35f; // 第一标定点(35%)
    cal_cmd[1] = MOTOR_MIN + (1.0f - MOTOR_MIN) * 0.60f; // 第二标定点(60%)

    for (i = 0; i < 2; i++)
    {
        Motor_Left_Forward();
        Motor_Right_Forward();
        Motor_LeftSpeed(cal_cmd[i]);
        Motor_RightSpeed(cal_cmd[i]);
        HAL_Delay(300 - 1);

        // 定时器计数器复位
        __HAL_TIM_SET_COUNTER(&Encoder_ML, 32768);
        __HAL_TIM_SET_COUNTER(&Encoder_MR, 32768);

        // 测速
        HAL_Delay(MOTOR_CAL_MEASURE_MS - 1);
        left_count = Motor_GetLeftEncoder();
        right_count = Motor_GetRightEncoder();

        // 停止电机
        Motor_LeftSpeed(0.0f);
        Motor_RightSpeed(0.0f);

        if (left_count == 0 || right_count == 0)
        {
            Error_Handler();
            return 0.0f;
        }

        if (left_count < 0)
            left_count = -left_count;
        if (right_count < 0)
            right_count = -right_count;

        // 记录该点的实测速度(计数/秒)
        cal_speed[i] = (float)(left_count + right_count) * 0.5f * 1000.0f / (float)MOTOR_CAL_MEASURE_MS;

        if (i == 0)
        {
            first_left = left_count;
            first_right = right_count;
        }
    }

    // 配速比(以第一标定点为准, 标定期间保持1.0不影响占空比)
    if (first_right != 0)
        speed_ratio *= (float)first_left / (float)first_right;

    // 拟合 duty = speed_ratio_k * speed + speed_ratio_d
    dv = cal_speed[1] - cal_speed[0];
    if (dv > 50.0f)
    {
        k = (cal_cmd[1] - cal_cmd[0]) / dv;
        d = cal_cmd[0] - k * cal_speed[0];
        vmax = (1.0f - d) / k;

        // 拟合结果合法性检查，异常时保留默认模型
        if (k > 1.0e-6f && k < 1.0e-2f && d > 0.0f && d < 0.9f &&
            vmax > 500.0f && vmax < 20000.0f)
        {
            speed_ratio_k = k;
            speed_ratio_d = d;
            speed_max = vmax;
        }
    }

    // 同步测速基准并启用闭环
    motor[0].last = motor[0].total + (int16_t)(__HAL_TIM_GET_COUNTER(&Encoder_ML) - 32768);
    motor[1].last = motor[1].total + (int16_t)(__HAL_TIM_GET_COUNTER(&Encoder_MR) - 32768);
    speed_loop_enabled = 1;
    HAL_TIM_Base_Start_IT(&Event_Motor_AutoSpeed);

    return speed_ratio;
}

void Motor_LeftSpeed(float speed)
{
    uint16_t s;

    motor[0].target = speed; // 闭环目标

    if (speed_loop_enabled)
        return; // 闭环期间PWM由速度环输出

    if (speed < MOTOR_MIN)
        s = 0;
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

    motor[1].target = speed; // 闭环目标

    if (speed_loop_enabled)
        return; // 闭环期间PWM由速度环输出

    if (speed < MOTOR_MIN)
        s = 0;
    else
        s = speed * speed_ratio * MOTOR_PWM_MAX;

    if (s > MOTOR_PWM_MAX)
        s = MOTOR_PWM_MAX;

    __HAL_TIM_SET_COMPARE(&PWM_Motor, TIM_CHANNEL_2, s); // 设置右电机PWM(Fast)
}

int16_t Motor_GetLeftEncoder(void)
{
    int16_t count;

    __disable_irq();
    count = __HAL_TIM_GET_COUNTER(motor[0].enc) - 32768;
    __HAL_TIM_SET_COUNTER(motor[0].enc, 32768); // 读取后清零计数器(Fast)
    motor[0].total += count;                    // 同步给速度环
    __enable_irq();

    return count;
}

int16_t Motor_GetRightEncoder(void)
{
    int16_t count;

    __disable_irq();
    count = __HAL_TIM_GET_COUNTER(motor[1].enc) - 32768;
    __HAL_TIM_SET_COUNTER(motor[1].enc, 32768); // 读取后清零计数器(Fast)
    motor[1].total += count;                    // 同步给速度环
    __enable_irq();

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

void Motor_AutoSpeed(TIM_HandleTypeDef *htim)
{
    Motor_Loop_t *m;
    int32_t total;
    int16_t delta;
    float duty;
    uint8_t i;

    if (htim->Instance != Event_Motor_AutoSpeed.Instance)
        return;

    for (i = 0; i < 2; i++)
    {
        m = &motor[i];

        // 总计数 = 主循环已读走的累计 + 当前硬件计数
        total = m->total + (int16_t)(__HAL_TIM_GET_COUNTER(m->enc) - 32768);
        delta = (int16_t)(total - m->last);
        m->last = total;

        // 1ms窗口测速 + 低通
        if (delta < 0)
            delta = -delta;
        m->speed += MOTOR_SPEED_ALPHA * ((float)delta * 1000.0f - m->speed);

        if (!speed_loop_enabled)
            continue;

        // 刹车/滑行时清目标并停止输出
        if (Motor_IsBrake(m))
        {
            m->target = 0.0f;
            Motor_SetDuty(i, 0.0f);
            continue;
        }

        if (m->target < MOTOR_MIN)
        {
            Motor_SetDuty(i, 0.0f);
            continue;
        }

        // 目标速度 -> 占空比(前馈 + P)
        duty = (m->target - MOTOR_MIN) / (1.0f - MOTOR_MIN) * speed_max;
        Motor_SetDuty(i, speed_ratio_k * (2.0f * duty - m->speed) + speed_ratio_d);
    }
}
