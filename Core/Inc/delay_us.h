#ifndef __DELAY_US_H
#define __DELAY_US_H

#include "main.h"

// 用 DWT 或简单空循环实现微秒暂停
void DelayUs(uint32_t us);

#endif /* __DELAY_US_H */
