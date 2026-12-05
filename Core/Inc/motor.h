#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim9;

#define MOTOR_PWM_MAX (uint16_t)(1680 - 1)              // 电机最大速度(PWM)
#define MOTOR_MIN (float)0.48                           // 电机最小停转速度
#define MOTOR_ENCODER_VAL (float)(13.0f * 2.0f * 20.0f) // 电机编码器圈周期:计数器频率*电机减速比
#define Pi2 (float)6.2831853f                           // 2Π

// 左电机正反转切换
#define Motor_Left_Forward()                                         \
    HAL_GPIO_WritePin(ML_Out1_GPIO_Port, ML_Out1_Pin, GPIO_PIN_SET); \
    HAL_GPIO_WritePin(ML_Out2_GPIO_Port, ML_Out2_Pin, GPIO_PIN_RESET)
#define Motor_Left_Backward()                                          \
    HAL_GPIO_WritePin(ML_Out1_GPIO_Port, ML_Out1_Pin, GPIO_PIN_RESET); \
    HAL_GPIO_WritePin(ML_Out2_GPIO_Port, ML_Out2_Pin, GPIO_PIN_SET)
#define Motor_Left_Toggle()                             \
    HAL_GPIO_TogglePin(ML_Out1_GPIO_Port, ML_Out1_Pin); \
    HAL_GPIO_TogglePin(ML_Out2_GPIO_Port, ML_Out2_Pin)

// 右电机正反转切换
#define Motor_Right_Forward()                                        \
    HAL_GPIO_WritePin(MR_Out1_GPIO_Port, MR_Out1_Pin, GPIO_PIN_SET); \
    HAL_GPIO_WritePin(MR_Out2_GPIO_Port, MR_Out2_Pin, GPIO_PIN_RESET)
#define Motor_Right_Backward()                                         \
    HAL_GPIO_WritePin(MR_Out1_GPIO_Port, MR_Out1_Pin, GPIO_PIN_RESET); \
    HAL_GPIO_WritePin(MR_Out2_GPIO_Port, MR_Out2_Pin, GPIO_PIN_SET)
#define Motor_Right_Toggle()                            \
    HAL_GPIO_TogglePin(MR_Out1_GPIO_Port, MR_Out1_Pin); \
    HAL_GPIO_TogglePin(MR_Out2_GPIO_Port, MR_Out2_Pin)

// 电机急停
#define Motor_Left_Stop()                                            \
    HAL_GPIO_WritePin(ML_Out1_GPIO_Port, ML_Out1_Pin, GPIO_PIN_SET); \
    HAL_GPIO_WritePin(ML_Out2_GPIO_Port, ML_Out2_Pin, GPIO_PIN_SET);
#define Motor_Right_Stop()                                           \
    HAL_GPIO_WritePin(MR_Out1_GPIO_Port, MR_Out1_Pin, GPIO_PIN_SET); \
    HAL_GPIO_WritePin(MR_Out2_GPIO_Port, MR_Out2_Pin, GPIO_PIN_SET);

// 电机初始化
// return 左电机:右电机矫正配速比
float Motor_Init(void);

// 设置左电机速度
// speed 速度 0.0-1.0
void Motor_LeftSpeed(float speed);

// 设置右电机速度
// speed 速度 0.0-1.0
void Motor_RightSpeed(float speed);

// 获取左电机编码器计数值
int16_t Motor_GetLeftEncoder(void);

// 获取右电机编码器计数值
int16_t Motor_GetRightEncoder(void);

// 获取左电机编码器步值(rad)
float Motor_GetLeftRad(void);

// 获取右电机编码器步值(rad)
float Motor_GetRightRad(void);

// 左电机控制模式
// len 转动指定步长（单位：rad）
void Motor_LeftControl(float rad);

// 右电机控制模式
// len 转动指定步长（单位：rad）
void Motor_RightControl(float rad);

// 设置电机配速比
// ratio 右电机/左电机配速比
// ratio_b 右电机-左电机配速偏移
// return 当前配速比
float Motor_SpeedRatio(float ratio_k, int16_t ratio_b);

#endif /* __MOTOR_H */
