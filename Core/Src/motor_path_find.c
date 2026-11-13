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
    float left;
    float right;

    if (motor_mode)
        pos = -pos;

    // 在基准速度上叠加差速修正，保持两轮同向前进
    left = (float)MOTOR_BASE + PID(_pid_left, pos, 0);
    right = (float)MOTOR_BASE - PID(_pid_right, pos, 0);

    Motor_SetPWM(left, right);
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
    Motor_SetPWM(MOTOR_PWM_TURN, MOTOR_PWM_TURN);
}

void Motor_Turn_right(void)
{
    Motor_Left_Forward();
    Motor_Right_Backward();
    Motor_SetPWM(MOTOR_PWM_TURN, MOTOR_PWM_TURN);
}

void Motor_Stop(void)
{
    Motor_SetPWM(0.0f, 0.0f);
}
