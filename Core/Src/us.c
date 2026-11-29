#include "main.h"
#include "us.h"

static uint32_t cycles_per_us; // 1us 对应的内核周期数

void Us_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycles_per_us = SystemCoreClock / 1000000;
}

void UsDelay(uint16_t us)
{
    uint32_t start;
    uint32_t end;

    end = us * cycles_per_us;
    start = DWT->CYCCNT;

    while ((DWT->CYCCNT - start) < end)
    {
        __NOP();
    }
}

uint64_t Us_Get(void)
{
    static uint32_t old;
    static uint32_t cycle = 0; // 溢出循环周期

    uint32_t time = DWT->CYCCNT / cycles_per_us;

    if (old > time)
        cycle++;

    old = time;

    return cycle * 0x100000000ULL / cycles_per_us + time; // 溢出周期折算为 us 后与当前回绕内时间相加
}
