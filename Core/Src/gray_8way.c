#include "gray_8way.h"
#include "us.h"

#define GRAY_DEBOUNCE_MAX (uint8_t)8 // 去抖最大重试次数

Gray_Pin_t Gray_Read_Fast(void)
{
  // 8 路探头全部接在同一个端口上，直接读一次 IDR 比逐位调用 HAL_GPIO_ReadPin 更快
  uint16_t idr = CL1_GPIO_Port->IDR;
  Gray_Pin_t val;

  val = (idr & CL1_Pin) ? 0x01 : 0x00;
  val |= (idr & CL2_Pin) ? 0x02 : 0x00;
  val |= (idr & CL3_Pin) ? 0x04 : 0x00;
  val |= (idr & CL4_Pin) ? 0x08 : 0x00;
  val |= (idr & CR1_Pin) ? 0x10 : 0x00;
  val |= (idr & CR2_Pin) ? 0x20 : 0x00;
  val |= (idr & CR3_Pin) ? 0x40 : 0x00;
  val |= (idr & CR4_Pin) ? 0x80 : 0x00;

#ifdef FIX_GRAY
  val |= 0x01;
  val |= 0x80;
#endif

  if (GRAY_REVERSE)
  {
    val = ~val;
  }

  return val;
}

Gray_Pin_t Gray_Read(void)
{
  uint8_t val = Gray_Read_Fast();
  uint8_t val_old;
  uint8_t retry = 0;

  UsDelay(60);
  val_old = Gray_Read_Fast();

  // 去抖
  while ((val != val_old) && (retry < GRAY_DEBOUNCE_MAX))
  {
    val_old = val;
    UsDelay(30);
    val = Gray_Read_Fast();
    retry++;
  }

  return val;
}

Gray_Pin_t Gray_toPos(float *pos, uint8_t *count)
{
  Gray_Pin_t val;            // 探头信息
  uint8_t i;                 // 探头序号
  int8_t err = 0;            // 探头总偏移量
  static int8_t err_old = 0; // 探头总偏移量(旧)
  static float pos_old;      // 偏移质心(旧)

  val = Gray_Read_Fast();

  // 统计压线的探头数量和权重
  for (i = 1, *count = 0; i <= 8; i++)
  {
    // 此处为白色背景、黑红线
    if (val & (1 << (i - 1)))
    {
      err += (i << 1) - 9;
      (*count)++;
    }
  }

  // 超过C_MAX时判断为分叉口，pos返回0
  if (*count > Gray_MAX - 2)
  {
    *pos = 0;
  }
  // 丢线 利用上一次的偏差找回
  else if (*count == 0 && (err_old == 1 || err_old == -1))
  {
    err = err_old;
    *pos = pos_old;
  }
  else if (*count != 0)
  {
    err_old = err;
    // 计算质心(归一化 7f: (float)err / *count 偏移计算出的最大值)
    *pos = ((float)err / *count) / 7.0f;
    // 一阶低通滤波
    *pos += GRAY_ALPHA * (pos_old - *pos);

    pos_old = *pos;
  }
  else
  {
    *pos = 0;
  }

  return val;
}

Gray_Pin_t Gray_toPos_Fast(float *pos, uint8_t *count)
{
  Gray_Pin_t val;            // 探头信息
  uint8_t i;                 // 探头序号
  int8_t err = 0;            // 探头总偏移量
  static int8_t err_old = 0; // 探头总偏移量(旧)
  static float pos_old;      // 偏移质心(旧)

  val = Gray_Read_Fast();

  // 统计压线的探头数量和权重
  for (i = 1, *count = 0; i <= 8; i++)
  {
    // 此处为白色背景、黑红线
    if (val & (1 << (i - 1)))
    {
      err += (i << 1) - 9;
      (*count)++;
    }
  }

  // 超过C_MAX时判断为分叉口，pos返回0
  if (*count > Gray_MAX)
  {
    *pos = 0;
  }
  // 丢线 利用上一次的偏差找回
  else if (*count == 0 && (err_old == 1 || err_old == -1))
  {
    err = err_old;
    *pos = pos_old;
  }
  else if (*count != 0)
  {
    err_old = err;
    // 计算质心(归一化 7f: (float)err / *count 偏移计算出的最大值)
    *pos = ((float)err / *count) / 7.0f;
    // 一阶低通滤波
    // *pos += GRAY_ALPHA * (pos_old - *pos);

    pos_old = *pos;
  }
  else
  {
    *pos = 0;
  }

  return val;
}
