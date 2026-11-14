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
    if (motor_mode)
        pos = -pos;

    // 在基准速度上叠加差速修正，保持两轮同向前进
    Motor_Speed(MOTOR_BASE + PID(_pid_left, pos, 0), MOTOR_BASE + PID(_pid_right, -pos, 0));
}

void Motor_FixLenControl(float len)
{
    float encoder_len = 0; // 电机编码器步长总数
    Motor_Speed(MOTOR_MIN + PID(_pid_left, 0, 0), MOTOR_MIN + PID(_pid_right, 0, 0)); // 最小精确速度

    Motor_GetLeftEncoder();  // 清零
    Motor_GetRightEncoder(); // 清零

    while (encoder_len < len)
    {
        encoder_len += (Motor_GetLeftLen() + Motor_GetRightLen()) / 2.0f;
    }

    Motor_Stop();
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
    Motor_Speed(MOTOR_PWM_TURN, MOTOR_PWM_TURN);
}

void Motor_Turn_right(void)
{
    Motor_Left_Forward();
    Motor_Right_Backward();
    Motor_Speed(MOTOR_PWM_TURN, MOTOR_PWM_TURN);
}

void Motor_Stop(void)
{
    Motor_Speed(0.0f, 0.0f);
}
