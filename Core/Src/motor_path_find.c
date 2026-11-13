#include "motor_path_find.h"

static uint8_t motor_mode = 0;

void Motor_PosPIDControl(float pos, PID_t *pid_left, PID_t *pid_right)
{
    float left;
    float right;

    if (motor_mode)
        pos = -pos;

    // 在基准速度上叠加差速修正，保持两轮同向前进
    left = (float)MOTOR_PWM_BASE + PID(pid_left, 0.0f, pos);
    right = (float)MOTOR_PWM_BASE - PID(pid_right, 0.0f, pos);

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
    Motor_SetPWM(0, 0);
}
