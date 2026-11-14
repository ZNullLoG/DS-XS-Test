#ifndef __MOTOR_PATH_FIND_H
#define __MOTOR_PATH_FIND_H

#include "main.h"
#include "motor.h"
#include "gray_8way.h"
#include "PID.h"

#define MOTOR_PWM_TURN 0.75f     // 电机最小转弯速度
#define MOTOR_ENCODER 13         // 电机编码器线数
#define MOTOR_ENCODER_SIZE 12.0f // 编码器分辨率（cm）

// 电机寻路初始化
void Motor_PathFind_Init(PID_t *pid_left, PID_t *pid_right);

// 电机Pos-PID自动控制
// pos > 0：黑线偏右，向右修正
// pos < 0：黑线偏左，向左修正
void Motor_PosPIDControl(float pos);

// 电机定长控制模式
// len 前进指定长度（单位：cm）
// 建议先使用 Motor_PosPIDControl() 进行误差校准
// 为保证精度和灵活性，需手动选择方向，将会自动停止
void Motor_FixLenControl(float len);

// 电机前进控制模式
void Motor_Forward(void);

// 电机后退控制模式
void Motor_Backward(void);

// 电机转向自动控制（左）
// 将会保持转向直到手动停止
void Motor_Turn_left(void);

// 电机转向自动控制（右）
// 将会保持转向直到手动停止
void Motor_Turn_right(void);

// 电机停止
// 会保持原方向
void Motor_Stop(void);

#endif /* __MOTOR_PATH_FIND_H */
