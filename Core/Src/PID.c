#include "PID.h"

void PID_Init(PID_t *pid, float kp, float ki, float kd, float min_err, float i_max, float d_alpha, float min_out, float max_out)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->min_err = min_err;
  pid->i_max = i_max;
  pid->d_alpha = d_alpha;
  pid->min_out = min_out;
  pid->max_out = max_out;

  PID_Reset(pid);
}

void PID_Reset(PID_t *pid)
{
  pid->err_old = 0.0f;
  pid->i_sum = 0.0f;
  pid->d_old = 0.0f;
}

// 统一计算入口: 积分/微分均按采样周期 dt 归一化, 保证不同调用频率下增益含义一致
static float PID_Calc(PID_t *pid, float err, float dt)
{
  float out, p_out, i_out, d_out;

  // 采样周期保护: 防止除零, 也防止环路卡顿后产生微分冲击
  if (dt < 0.0001f)
    dt = 0.0001f;
  else if (dt > 0.05f)
    dt = 0.05f;

  // 最小误差处理
  if ((err > 0.0f ? err : -err) < pid->min_err)
    err = 0.0f;

  // 比例项
  p_out = pid->kp * err;

  // 积分项(按 dt 累积)
  pid->i_sum += err * dt;
  // 积分项饱和
  if (pid->i_sum > pid->i_max)
    pid->i_sum = pid->i_max;
  else if (pid->i_sum < -pid->i_max)
    pid->i_sum = -pid->i_max;

  i_out = pid->ki * pid->i_sum;

  // 微分项(按 dt 归一化 + 一阶滤波)
  d_out = pid->kd * (err - pid->err_old) / dt;
  d_out = (1.0f - pid->d_alpha) * d_out + pid->d_alpha * pid->d_old;
  pid->d_old = d_out;

  // 输出计算
  out = p_out + i_out + d_out;
  // 输出截断
  if (out < pid->min_out)
    out = pid->min_out;
  else if (out > pid->max_out)
    out = pid->max_out;

  pid->err_old = err;
  return out;
}

// 兼容旧接口: 无采样周期时使用 PID_DEFAULT_DT
float PID(PID_t *pid, float val, float val_target)
{
  return PID_Calc(pid, val - val_target, PID_DEFAULT_DT);
}

// 带采样周期接口: 积分/微分按 dt 归一化
float PID_Step(PID_t *pid, float err, float dt)
{
  return PID_Calc(pid, err, dt);
}
