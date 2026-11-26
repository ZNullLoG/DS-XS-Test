#ifndef __PID_H
#define __PID_H

// 不带采样周期的 PID() 使用的默认周期(s)
// 新的控制环路请优先使用 PID_Step() 显式传入采样周期
#define PID_DEFAULT_DT (float)0.01

// PID参数
typedef struct
{
  float kp; // 比例增益: 反馈力度   -变化强度
  float ki; // 积分增益: 惯性强度   -清除稳定的误差(不适用于1s内较大的变化)
  float kd; // 微分增益: 抖动阻尼   -预测并平滑高速抖动(不适用于1ms内较大的变化)

  float min_err; // 最小误差: 低于此值将被视为零，产生过大波动
  float i_max;   // 积分项饱和值
  float d_alpha; // 微分项滤波器: 越大越平滑
  float min_out; // 最小截断输出: 输出的最小值，低于此值将截断为 min_out
  float max_out; // 最大输出: 输出的最大值，超过此值将截断为 max_out

  float err_old; // 旧误差
  float i_sum;   // 积分量
  float d_old;   // 旧微分量
} PID_t;

// PID创建
// PID_t PID参数
// kp 比例增益   -变化强度
// ki 积分增益   -清除稳定的误差(不适用于1s内较大的变化)
// kd 微分增益   -预测并平滑高速抖动(不适用于1ms内较大的变化)
// min_err 最小误差: 低于此值将被视为零，产生过大波动
// d_alpha 微分项滤波器: 越大越平滑
// i_max   积分项饱和值
// min_out 最小截断输出: 输出的最小值，低于此值将截断为 min_out
// max_out 最大输出: 输出的最大值，超过此值将截断为 max_out
void PID_Init(PID_t *pid, float kp, float ki, float kd, float min_err, float i_max, float d_alpha, float min_out, float max_out);

// PID状态复位
// 切换控制模式/方向/被控量时必须调用，否则残留的积分与微分会造成输出冲击
void PID_Reset(PID_t *pid);

// PID计算(兼容旧接口，固定使用 PID_DEFAULT_DT 作为采样周期)
// val        当前值
// val_target 目标值
// return     控制量
float PID(PID_t *pid, float val, float val_target);

// PID计算(带采样周期，积分/微分按 dt 归一化)
// err 当前误差(已含符号，等价于目标值为0)
// dt  距上次调用的时间(s)，建议 0.001~0.05
// return 控制量
float PID_Step(PID_t *pid, float err, float dt);

#endif /* __PID_H */
