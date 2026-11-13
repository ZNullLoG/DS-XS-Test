#include "key.h"

// 消抖后返回本次新按下的按键，无按键返回 0
uint8_t Key_Scan(void)
{
    static uint8_t last_raw = 0;     // 上一次读到的原始电平
    static uint8_t stable = 0;       // 消抖后的稳定状态
    static uint32_t change_tick = 0; // 上一次电平变化的时间
    uint8_t raw = 0;
    uint8_t pressed;

    if (KEY0)
        raw |= KEY0_Scan;
    if (KEY1)
        raw |= KEY1_Scan;
    if (KEY_WKUP)
        raw |= KEY_WKUP_Scan;

    if (raw != last_raw)
    {
        last_raw = raw;
        change_tick = HAL_GetTick();
    }
    else if (HAL_GetTick() - change_tick >= KEY_DEBOUNCE_MS)
    {
        pressed = raw & ~stable; // 只在按下瞬间触发一次
        stable = raw;
        return pressed;
    }

    return 0;
}
