#ifndef __DELAY_US_H
#define __DELAY_US_H

#include "main.h"

// 微秒暂停（基于 DWT 周期计数器，单次最长 65535us）
// 建议 5us 以上
static inline void DelayUs(uint16_t us)
{
    static uint32_t cycles_per_us = 0; // 1us 对应的内核周期数，首次调用时缓存
    uint32_t start;
    uint32_t end = us * cycles_per_us;

    if (cycles_per_us == 0) // 首次调用时使能，重复执行无副作用
    {
        CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
        DWT->CYCCNT = 0;
        DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
        cycles_per_us = SystemCoreClock / 1000000;
    }

    start = DWT->CYCCNT;

    while ((DWT->CYCCNT - start) < end)
    {
    }
}

#endif /* __DELAY_US_H */
