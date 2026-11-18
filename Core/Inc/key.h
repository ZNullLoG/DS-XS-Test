#ifndef __KEY_H
#define __KEY_H

#include "main.h"

#define KEY0 !HAL_GPIO_ReadPin(Key0_GPIO_Port, Key0_Pin)            // KEY0
#define KEY1 !HAL_GPIO_ReadPin(Key1_GPIO_Port, Key1_Pin)            // KEY1
#define KEY_WKUP HAL_GPIO_ReadPin(Key_WKUP_GPIO_Port, Key_WKUP_Pin) // KEY_WKUP

#define KEY_DEBOUNCE_MS (uint8_t)8 // 按键消抖时间(ms)

// Key_Scan 返回值：本次新按下的按键，无按键为 0，可同时包含多个位
#define KEY0_Scan 0x01     // KEY0 按下
#define KEY1_Scan 0x02     // KEY1 按下
#define KEY_WKUP_Scan 0x04 // KEY_WKUP 按下

uint8_t Key_Scan(void); // 按键扫描：消抖 + 边沿检测，需在主循环中周期调用

#endif /* __KEY_H */
