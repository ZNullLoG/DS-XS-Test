#include "PID.h"

void PID_Init(PID_t *pid, float kp, float ki, float kd, float min_err, float d_alpha, float i_max, float min_out, float max_out)
{
  pid->kp = kp;
  pid->ki = ki;
  pid->kd = kd;
  pid->min_err = min_err;
  pid->d_alpha = d_alpha;
  pid->i_max = i_max;
  pid->min_out = min_out;
  pid->max_out = max_out;

  pid->err_old = 0.0f;
  pid->i_sum = 0.0f;
  pid->d_old = 0.0f;
}

float PID(PID_t *pid, float val, float val_target)
{
  float err = val_target - val;
  float out, p_out, i_out, d_out;

  // 最小误差处理
  if ((err > 0.0f ? err : -err) < pid->min_err)
    err = 0.0f;

  // 比例项
  p_out = pid->kp * err;

  // 积分项
  pid->i_sum += err;
  // 积分项饱和
  if (pid->i_sum > pid->i_max)
    pid->i_sum = pid->i_max;
  else if (pid->i_sum < -pid->i_max)
    pid->i_sum = -pid->i_max;

  i_out = pid->ki * pid->i_sum;

  // 微分项
  d_out = pid->kd * (err - pid->err_old);
  d_out = d_out * pid->d_alpha + (1 - pid->d_alpha) * pid->d_old;
  pid->d_old = d_out;

  // 输出计算
  out = p_out + i_out + d_out;
  // 输出截断
  if ((out > 0.0f ? out : -out) < pid->min_out)
    out = 0;
  else if (out > pid->max_out)
    out = pid->max_out;
  else if (out < -pid->max_out)
    out = -pid->max_out;

  pid->err_old = err;
  return out;
}
