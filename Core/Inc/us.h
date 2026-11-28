#ifndef __DELAY_US_H
#define __DELAY_US_H

#include "main.h"

// us控制初始化
void Us_Init(void);

// 微秒暂停（基于 DWT 周期计数器，单次最长 65535us）
// 建议 3us 以上
void UsDelay(uint16_t us);

// us时刻获取
uint64_t Us_Get(void);

#endif /* __DELAY_US_H */
