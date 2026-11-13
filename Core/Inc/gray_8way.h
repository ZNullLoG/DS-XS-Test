#ifndef __GRAY_8WAY_H
#define __GRAY_8WAY_H

#include "main.h"

// 8路引脚信息，详见 C_Read(void)
typedef uint8_t Gray_Pin_t;

// 获取探头信息
Gray_Pin_t Gray_Read_Fast(void);

// 获取探头信息（防抖）
Gray_Pin_t Gray_Read(void);

// 读取探头信息并转化为偏移数据
// pos    质心偏移量
// count  探头计数值
// return 探头信息
#define GRAY_ALPHA (float)0.875  // 抖动缓冲系数：越小变化越快
#define Gray_MAX (uint8_t)6 // 探头计数停运值：超过时判断为分叉口
#define GRAY_REVERSE 1 // 探头灰度值取反
Gray_Pin_t Gray_toPos(float *pos, uint8_t *count);

#endif /* __GRAY_8WAY_H */
