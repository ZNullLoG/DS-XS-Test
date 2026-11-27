#ifndef __PID_H
#define __PID_H

#include "main.h"

// PID参数
typedef struct
{
  float kp; // 比例增益: 反馈力度   -变化强度
  float ki; // 积分增益: 惯性强度   -清除稳定的误差(不适用于1s内较大的变化)
  float kd; // 微分增益: 抖动阻尼   -预测并平滑高速抖动(不适用于1ms内较大的变化)

  float min_err; // 最小误差: 低于此值将被视为零，防止产生过大波动
  float max_err; // 最大误差变化量: 高于此值将被视为零，防止产生过大波动
  float i_max;   // 积分项饱和值
  float d_alpha; // 微分项滤波器: 越大越预测越平滑
  float min_out; // 最小截断输出: 输出的最小值，低于此值将截断为0，防止抖动
  float max_out; // 最大输出: 输出的最大值，超过此值将截断为最大值，防止过大输出

  float err_old;     // 旧误差
  float i_sum;       // 积分量
  float d_old;       // 旧微分量
  uint64_t time_old; // 上次更新时间
} PID_t;

// PID创建
// PID_t PID参数
// kp 比例增益   -变化强度
// ki 积分增益   -清除稳定的误差(不适用于1s内较大的变化)
// kd 微分增益   -预测并平滑高速抖动(不适用于1ms内较大的变化)
// min_err 最小误差: 低于此值将被视为零，产生过大波动
// d_alpha 微分项滤波器: 越大越预测越平滑
// i_max   积分项饱和值
// min_out 最小截断输出: 输出的最小值，低于此值将截断为0，防止抖动
// max_out 最大输出: 输出的最大值，超过此值将截断为最大值，防止过大输出
void PID_Init(PID_t *pid, float kp, float ki, float kd, float min_err, float max_err, float i_max, float d_alpha, float min_out, float max_out);

// PID计算
// val        当前值
// val_target 目标值
// return     控制量
float PID(PID_t *pid, float val, float val_target);

#endif /* __PID_H */
