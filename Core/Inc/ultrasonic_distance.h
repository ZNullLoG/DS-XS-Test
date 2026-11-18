#ifndef __ULTRASONIC_DISTANCE_H
#define __ULTRASONIC_DISTANCE_H

#include "main.h"
#include "delay_us.h"

extern TIM_HandleTypeDef htim1;

#define USD_SPEED (uint16_t)340 // 声波速度(mm/ms)

// 超声波初始化
void USD_Init(void);

// 开始超声波
// 主意: 超声波测距耗时较长，
// 如果在测量未完成时使用同一个传感器
// USD_L/R 将会自动阻塞直到测量完成
void USD_Start();

// 启用左超声波
// distance 超声波测距返回值，未完成时返回-1.0f
void USD_L(float *distance);

// 启用右超声波
// distance 超声波测距返回值，未完成时返回-1.0f
void USD_R(float *distance);

// 超声波中断处理服务
// 将其放入中断处理并传入参数
inline void USD_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);

#endif /* __ULTRASONIC_DISTANCE_H */
