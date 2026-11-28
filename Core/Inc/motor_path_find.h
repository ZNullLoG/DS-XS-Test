#ifndef __MOTOR_PATH_FIND_H
#define __MOTOR_PATH_FIND_H

#include "main.h"
#include "motor.h"
#include "gray_8way.h"
#include "PID.h"

#define MOTOR_BASE (float)0.53                       // 电机基础速度
#define MOTOR_TURN_L (float)0.54                     // 左电机转弯速度
#define MOTOR_TURN_R (float)0.5                      // 右电机转弯速度
#define MOTOR_TURN_F_L (float)0.4                    // 左电机转弯摩擦(1-f)
#define MOTOR_TURN_F_R (float)0.3                    // 右电机转弯摩擦(1-f)
#define MOTOR_GRAY_SPACING (float)(15.0 - 6.5 - 1.5) // 电机与灰度传感器距离-轮胎间距-偏移(cm)
#define CAR_SPACING (float)18                        // 车体长度(cm)
#define MOTOR_ENCODER_LEN (float)(2.25 * 0.5)        // 编码器对应的轮胎半径(cm)

// 电机寻路初始化
void Motor_PathFind_Init(PID_t *pid_left, PID_t *pid_right);

// 电机Pos-PID自动控制
// pos > 0：黑线偏右，向右修正
// pos < 0：黑线偏左，向左修正
// 支持Motor_Backward(void)的后退自动反转
void Motor_PosPIDControl(float pos);

// 电机定长控制模式
// len 前进指定长度(单位：cm)
// 负值时后退，会恢复电机方向
// 建议先使用 Motor_PosPIDControl() 进行误差校准
// 为保证精度和灵活性，需手动选择方向，将会自动停止
void Motor_FixLenControl(float len);

// 电机转向自动控制
// 自动停止
// dir 转向要经过的分叉口分支
// dir<0: 左转, dir>0: 右转
// forward 是否进行前进校准(先前进一段距离再转弯)
// 例如 0: 直行 1: 转向后遇到的第一分支 2:...
void Motor_TurnControl(int8_t dir, int8_t forward);

// 电机前进控制模式
void Motor_Forward(void);

// 电机后退控制模式
void Motor_Backward(void);

// 电机转向控制（左）
// 将会保持转向直到手动停止
void Motor_Turn_left(void);

// 电机转向控制（右）
// 将会保持转向直到手动停止
void Motor_Turn_right(void);

// 电机停止
// 会保持原方向
void Motor_Stop(void);

#endif /* __MOTOR_PATH_FIND_H */
