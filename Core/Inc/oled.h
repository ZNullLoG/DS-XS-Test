#ifndef __OLED_H
#define __OLED_H

#include "main.h"
#include "delay_us.h"

#define OLED_SCLK_Clr()                                                      \
    {                                                                        \
        HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET); \
    } // SCL 时钟
#define OLED_SCLK_Set()                                                    \
    {                                                                      \
        HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET); \
    } // SCL 时钟

#define OLED_SDIN_Clr()                                                      \
    {                                                                        \
        HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET); \
    } // SDA 数据
#define OLED_SDIN_Set()                                                    \
    {                                                                      \
        HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET); \
    } // SDA 数据

#define OLED_CMD 0  // 写命令
#define OLED_DATA 1 // 写数据

void OLED_Refresh(void);                                            // 更新显存到OLED：每次显示内容后调用；若屏幕频闪，检查清屏是否写进了循环
void OLED_Clear(void);                                              // 清屏：清除所有显示，让屏幕黑屏
void OLED_DrawPoint(uint8_t x, uint8_t y);                          // 画点：OLED_DrawPoint(x, y)
void OLED_DrawLine(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2); // 画线：OLED_DrawLine(x1, y1, x2, y2)
void OLED_ShowChar(uint8_t x, uint8_t y, uint8_t chr);              // 显示字符（ASCII）：OLED_ShowChar(x, y, chr)
void OLED_ShowString(uint8_t x, uint8_t y, uint8_t *chr);           // 显示字符串：OLED_ShowString(x, y, str)
void OLED_ShowNum(uint8_t x, uint8_t y, uint32_t num, uint8_t len); // 显示数字：OLED_ShowNum(x, y, num, len)
void OLED_ShowChinese(uint8_t x, uint8_t y, uint8_t num);           // 显示汉字：OLED_ShowChinese(x, y, index)
void OLED_ClearPoint(uint8_t x, uint8_t y);                         // 清除一个点：OLED_ClearPoint(x, y)
void OLED_Clear_BP(uint8_t x1, uint8_t y1, uint8_t x2, uint8_t y2); // 清除区域内的图像：OLED_Clear_BP(x1, y1, x2, y2)
void OLED_Init(void);                                               // OLED 初始化：OLED_Init()

#endif
