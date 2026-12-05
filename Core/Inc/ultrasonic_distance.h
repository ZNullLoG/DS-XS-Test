#ifndef __ULTRASONIC_DISTANCE_H
#define __ULTRASONIC_DISTANCE_H

#include "main.h"

extern TIM_HandleTypeDef htim1;

#define USD_SPEED (uint16_t)(340 * 8) // 声波速度(mm/ms)*计时器减速倍数

// 触发脉冲宽度(us)：HC-SR04 要求 >=10us，20us 留余量
#define USD_TRIG_PULSE_US 20u

// 同一路两次触发的最小间隔(us)：模块最长回波约 38ms，取 65ms
// 避免在上一轮测量还没结束时再次触发（否则模块会忽略触发，表现为"不灵敏"）
// 设为 0 可关闭该限制
#define USD_MIN_INTERVAL_US 65000u

// 左右轮流触发时等待上一路结束的超时(us)：HC-SR04 无回波时 ECHO 最长约 38ms
#define USD_MEASURE_TIMEOUT_US 40000u

// 有效回波最大宽度(tick)：8us/tick，5000tick 约 40ms，超过按无回波处理
#define USD_MAX_ECHO_TICKS 5000u

// 超声波初始化
void USD_Init(void);

// 发送触发脉冲：内部完成"计数清零->拉高->固定脉宽->拉低"
// 即使调用方漏调本函数，TRIG 也不会停留在高电平
void USD_Start(void);

// 启用左超声波（仅登记请求，真正拉高 TRIG 在 USD_Start 中完成）
// distance 超声波测距返回值(cm)，未完成时返回-1.0f
void USD_L(float *distance);

// 启用右超声波（仅登记请求，真正拉高 TRIG 在 USD_Start 中完成）
// distance 超声波测距返回值(cm)，未完成时返回-1.0f
void USD_R(float *distance);

// 超声波中断处理服务
// 将其放入中断处理并传入参数
void USD_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim);

#endif /* __ULTRASONIC_DISTANCE_H */
