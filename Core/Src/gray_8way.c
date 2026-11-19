#include "gray_8way.h"
#include "delay_us.h"

Gray_Pin_t Gray_Read_Fast(void)
{
  Gray_Pin_t val = 0;
  val |= HAL_GPIO_ReadPin(CL1_GPIO_Port, CL1_Pin);
  val |= HAL_GPIO_ReadPin(CL2_GPIO_Port, CL2_Pin) << 1;
  val |= HAL_GPIO_ReadPin(CL3_GPIO_Port, CL3_Pin) << 2;
  val |= HAL_GPIO_ReadPin(CL4_GPIO_Port, CL4_Pin) << 3;
  val |= HAL_GPIO_ReadPin(CR1_GPIO_Port, CR1_Pin) << 4;
  val |= HAL_GPIO_ReadPin(CR2_GPIO_Port, CR2_Pin) << 5;
  val |= HAL_GPIO_ReadPin(CR3_GPIO_Port, CR3_Pin) << 6;
  val |= HAL_GPIO_ReadPin(CR4_GPIO_Port, CR4_Pin) << 7;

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

  DelayUs(60);
  val_old = Gray_Read_Fast();

  // 去抖
  while (val != val_old)
  {
    val_old = val;
    DelayUs(30);
    val = Gray_Read_Fast();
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
  for (i = 0, *count = 0; i <= 7; i++)
  {
    // 此处为白色背景、黑红线
    if (!(val & (1 << i)))
    {
      err += (i << 1) - 7;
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
    // 计算质心(归一化 10f: 1+2+3+4)
    *pos = ((float)err / *count) / 10.0f;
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
