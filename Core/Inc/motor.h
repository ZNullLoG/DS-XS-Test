#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim4;
extern TIM_HandleTypeDef htim9;

#define MOTOR_PWM_MAX 65535  // 电机最大速度
#define MOTOR_PWM_BASE 32767 // 电机基础速度
#define MOTOR_PWM_MIN 8191   // 电机最小停转速度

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

// 电机初始化
void Motor_Init(void);

// 设置电机PWM
// pwm_left  左电机PWM值
// pwm_right 右电机PWM值
void Motor_SetPWM(uint16_t pwm_left, uint16_t pwm_right);

// 获取左电机编码器计数值
int16_t Motor_GetLeftEncoderCount(void);

// 获取右电机编码器计数值
int16_t Motor_GetRightEncoderCount(void);

#endif /* __MOTOR_H */
