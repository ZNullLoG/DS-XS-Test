#include "motor_path_find.h"
#include "key.h"
#include "oled.h"

static uint8_t motor_mode = 0;
static PID_t *_pid_left;
static PID_t *_pid_right;

static uint32_t _tick_pos = 0; // 巡线PID上次采样时刻(ms)
static uint32_t _tick_len = 0; // 定长PID上次采样时刻(ms)
static uint32_t _tick_diff = 0; // 大差速持续时间计时(防绕圈看门狗)
static float _len_err_f = 0.0f;  // 定长误差低通值(编码器差分量化噪声大)
static float _last_u = 0.0f;      // 最近一次巡线的差速控制量(给黑匣子用)
static uint32_t _spin_enc_l = 0;   // 自转期间左轮编码器累计变化量(诊断用)
static uint32_t _spin_enc_r = 0;   // 自转期间右轮编码器累计变化量(诊断用)
static uint32_t _spin_extra = 0;   // 名义时间之外"补转"的毫秒数(诊断用)
static uint8_t _spin_cnt_min = 0;  // 自转期间探头条压线数最小
static uint8_t _spin_cnt_max = 0;  // 自转期间探头条压线数最大

// 计算本次采样周期(s)：限制在1ms~50ms，避免环路卡顿时放大微分冲击
static float Motor_Dt(uint32_t *tick)
{
    uint32_t now = HAL_GetTick();
    float dt = (float)(now - *tick) * 0.001f;

    *tick = now;

    if (dt < 0.001f)
        dt = 0.001f;
    else if (dt > 0.050f)
        dt = 0.050f;

    return dt;
}

// 复位PID状态：切换模式/方向/被控量时调用，避免残留量造成输出冲击
static void Motor_PIDReset(void)
{
    if (_pid_left != 0)
        PID_Reset(_pid_left);
    if (_pid_right != 0)
        PID_Reset(_pid_right);

    _tick_pos = HAL_GetTick();
    _tick_len = _tick_pos;
    _tick_diff = 0;
}

void Motor_PathFind_Init(PID_t *pid_left, PID_t *pid_right)
{
    _pid_left = pid_left;
    _pid_right = pid_right;

    Motor_Stop();
}

void Motor_PosPIDControl(float pos)
{
    float err = motor_mode ? -pos : pos;
    float u;
    uint32_t now = HAL_GetTick();

    // 单个PID输出镜像到两轮：保证左右差速严格对称(右轮机械差异由speed_ratio补偿)
    u = PID_Step(_pid_left, err, Motor_Dt(&_tick_pos));

    if (u > MOTOR_POS_UMAX)
        u = MOTOR_POS_UMAX;
    else if (u < -MOTOR_POS_UMAX)
        u = -MOTOR_POS_UMAX;

    // 防绕圈看门狗：只有"输出持续饱和"才判定失控(长期顶在 UMAX 还纠不回来)
    // 正常纠偏(|u| < 0.95*UMAX)不参与计时，否则会把正常转向也强行打断
    if ((u >= MOTOR_POS_UMAX * MOTOR_ANTISPIN_LEVEL) ||
        (u <= -MOTOR_POS_UMAX * MOTOR_ANTISPIN_LEVEL))
    {
        if (_tick_diff == 0)
            _tick_diff = now;

        if ((now - _tick_diff) > MOTOR_ANTISPIN_MS)
            u = 0.0f; // 强制直行，直到偏差回落到 MOTOR_ANTISPIN_RESET 以内
    }
    else if ((u < MOTOR_POS_UMAX * MOTOR_ANTISPIN_RESET) &&
             (u > -MOTOR_POS_UMAX * MOTOR_ANTISPIN_RESET))
    {
        _tick_diff = 0;
    }

    _last_u = u;

    Motor_LeftSpeed(MOTOR_BASE + u);
    Motor_RightSpeed(MOTOR_BASE - u);
}

// 定长控制：以"时间"为主基准，编码器只用于两轮同步
// 原因：编码器"每圈脉冲数"未标定(52 很可能是电机轴一圈脉冲，轮子一圈还要乘减速比)，
//       用编码器算绝对距离会把 8.5cm 算成 0.2cm，导致动作瞬间"完成"
void Motor_FixLenControl(float len)
{
    int16_t enc_l, enc_r;
    float diff = 0.0f; // 左右计数差(只用差值，与编码器刻度无关)
    float dist = 0.0f; // 编码器里程(仅作到位参考)
    float u;
    uint32_t t_start;
    uint32_t ms_min;
    uint32_t ms_max;

    if (len <= 0.0f) // 非法目标值，直接停车
    {
        Motor_Stop();
        return;
    }

    // 名义耗时 = 距离 / 速度；实际最多延长 MOTOR_LEN_MS_MAX_RATIO 倍
    ms_min = (uint32_t)(len / MOTOR_CM_PER_SEC * 1000.0f);
    if (ms_min < 50)
        ms_min = 50;
    ms_max = (uint32_t)(ms_min * MOTOR_LEN_MS_MAX_RATIO);

    Motor_GetLeftEncoder();
    Motor_GetRightEncoder();
    Motor_PIDReset();
    _len_err_f = 0.0f;

    Motor_LeftSpeed(MOTOR_LEN_BASE);
    Motor_RightSpeed(MOTOR_LEN_BASE);

    t_start = HAL_GetTick();

    while (HAL_GetTick() - t_start < ms_max)
    {
        enc_l = Motor_GetLeftEncoder();
        enc_r = Motor_GetRightEncoder();

        diff += (float)((enc_l > 0 ? enc_l : -enc_l) - (enc_r > 0 ? enc_r : -enc_r));
        dist += (((enc_l > 0 ? enc_l : -enc_l) + (enc_r > 0 ? enc_r : -enc_r)) * 0.5f) *
                MOTOR_ENCODER_SIZE * MOTOR_ENCODER_LEN;

        // 两轮同步：用累计计数差做PID，刻度不准也能保证左右走一样远
        // 【符号很关键】diff > 0 = 左轮走得多 → 要让左轮慢、右轮快 → 误差必须取 -diff。
        // R26 之前误写成 +diff：PID 输出 u>0 又把左轮加速，成了正反馈，
        // u 立刻顶到 ±MOTOR_LEN_UMAX(0.08)，左右变成 0.43/0.27 → 每个定长段都在画弧；
        // 倒车时这条弧看起来就是"车要打圈"。
        _len_err_f += MOTOR_LEN_ERR_ALPHA * (-diff / MOTOR_LEN_SYNC_SCALE - _len_err_f);
        u = PID_Step(_pid_right, _len_err_f, Motor_Dt(&_tick_len));

        if (u > MOTOR_LEN_UMAX)
            u = MOTOR_LEN_UMAX;
        else if (u < -MOTOR_LEN_UMAX)
            u = -MOTOR_LEN_UMAX;

        Motor_LeftSpeed(MOTOR_LEN_BASE + u);
        Motor_RightSpeed(MOTOR_LEN_BASE - u);

        // 时间到 + 编码器也认为到位 → 结束；编码器刻度失真时由 ms_max 兜底
        if ((HAL_GetTick() - t_start >= ms_min) && (dist >= len))
            break;

        HAL_Delay(MOTOR_LEN_PERIOD_MS); // 固定采样周期，保证PID的dt有意义
    }

    Motor_Stop();
}

// 开环直行 + 编码器同步：方向保持调用前的设置（Motor_Forward/Motor_Backward 已设）
// 只保证两轮走得一样多，不做距离计算；停下条件由外部传感器给(count >= self stop_cnt)
uint8_t Motor_StraightSync(float base, uint32_t ms, uint8_t stop_cnt)
{
    float pos = 0.0f;
    uint8_t count = 0;
    int16_t enc_l, enc_r;
    float diff = 0.0f;
    float u;
    uint32_t t0 = HAL_GetTick();

    Motor_PIDReset();
    _len_err_f = 0.0f;

    while (HAL_GetTick() - t0 < ms)
    {
        Gray_toPos(&pos, &count);
        Motor_TraceSample(pos, count);

        if ((stop_cnt != 0) && (count >= stop_cnt))
        {
            Motor_Stop();
            return 1;
        }

        enc_l = Motor_GetLeftEncoder();
        enc_r = Motor_GetRightEncoder();
        diff += (float)((enc_l > 0 ? enc_l : -enc_l) - (enc_r > 0 ? enc_r : -enc_r));

        // 与 FixLen 相同的同步逻辑(误差取 -diff，原因见 FixLen 里的注释)
        _len_err_f += MOTOR_LEN_ERR_ALPHA * (-diff / MOTOR_LEN_SYNC_SCALE - _len_err_f);
        u = PID_Step(_pid_right, _len_err_f, Motor_Dt(&_tick_len));

        if (u > MOTOR_LEN_UMAX)
            u = MOTOR_LEN_UMAX;
        else if (u < -MOTOR_LEN_UMAX)
            u = -MOTOR_LEN_UMAX;

        Motor_LeftSpeed(base + u);
        Motor_RightSpeed(base - u);

        HAL_Delay(MOTOR_LEN_PERIOD_MS);
    }

    Motor_Stop();

    return 0;
}

// 起步防误判：先驶离起跑线/终点线(粗线)，避免被当成第一个分叉口
// Gray_toPos 只区分有线/无线，起点/终点红线和 A/B/C 分叉线在灰度上没有区别
void Motor_LeaveStartLine(void)
{
    float pos = 0.0f;
    uint8_t count = 0;
    uint32_t t_start = HAL_GetTick();

    Gray_toPos(&pos, &count);

    // 正常在主道上 count 只有1~2；压到粗线(起跑/终点/分叉)时 count>=6
    while ((count > 2) && (HAL_GetTick() - t_start < MOTOR_START_MS))
    {
        Gray_toPos(&pos, &count);
        Motor_PosPIDControl(pos);
    }
}

// 设置自转方向(两轮反向)并给出速度
// left 1=左转(左轮后退+右轮前进) 0=右转(左轮前进+右轮后退)
static void Motor_SpinDrive(uint8_t left)
{
    if (left)
    {
        Motor_Left_Backward();
        Motor_Right_Forward();
    }
    else
    {
        Motor_Left_Forward();
        Motor_Right_Backward();
    }

    Motor_LeftSpeed(MOTOR_SPIN);
    Motor_RightSpeed(MOTOR_SPIN);
}

// 编码器两次读数的差值(取绝对值)，处理 16 位计数器回环
static uint32_t Motor_EncDelta(int16_t now, int16_t prev)
{
    int32_t d = (int32_t)now - (int32_t)prev;

    if (d < 0)
        d = -d;
    if (d > 30000) // 计数器回环：0<->65535，此时真实增量是 65536-|d|
        d = 65536 - d;

    return (uint32_t)d;
}

// 原地自转固定角度：按"人工标定的时间"定角，行为完全确定、可复现
// 若"命令左转、实际右转"，把 MOTOR_SPIN_INVERT 改成 1 即可(不用改接线)
// 原地自转 → 编码器闭环定角（见 Motor_SpinFixed）
// 自转期间每 10ms 采一次：灰度(回放可看线怎么扫过探头条) + 两轮编码器累计增量(定角用)
static void Motor_SpinSample(int16_t *prev_l, int16_t *prev_r)
{
    float pos = 0.0f;
    uint8_t count = 0;
    int16_t enc_l, enc_r;

    HAL_Delay(MOTOR_SPIN_SAMPLE_MS);

    Gray_toPos(&pos, &count);
    Motor_TraceSample(pos, count);

    if (count < _spin_cnt_min)
        _spin_cnt_min = count;
    if (count > _spin_cnt_max)
        _spin_cnt_max = count;

    enc_l = Motor_GetLeftEncoder();
    enc_r = Motor_GetRightEncoder();
    _spin_enc_l += Motor_EncDelta(enc_l, *prev_l);
    _spin_enc_r += Motor_EncDelta(enc_r, *prev_r);
    *prev_l = enc_l;
    *prev_r = enc_r;
}

static void Motor_SpinFixed(uint8_t left)
{
    uint32_t t0;
    uint32_t dt;
    int16_t prev_l, prev_r;
    float u;

#if MOTOR_SPIN_INVERT
    left = (left != 0) ? 0 : 1;
#endif

    Motor_SpinDrive(left);

    // 诊断：清空累计量，开始记录"这次自转两轮到底有没有转"
    _spin_enc_l = 0;
    _spin_enc_r = 0;
    _spin_extra = 0;
    _spin_cnt_min = 255;
    _spin_cnt_max = 0;
    prev_l = Motor_GetLeftEncoder();
    prev_r = Motor_GetRightEncoder();

    t0 = HAL_GetTick();

    // 闭环定角：转到"两轮计数之和"达到 MOTOR_SPIN_CNT(≈90°)为止，最多 MOTOR_SPIN_MS_MAX。
    // 两轮进度修正：只给"落后那一轮"加占空比，绝不降低领先轮——
    // 降低占空比会让轮子掉进静摩擦死区直接停住，计数上不去，一路转到上限(实测变成掉头)。
    while ((HAL_GetTick() - t0) < MOTOR_SPIN_MS_MAX)
    {
        Motor_SpinSample(&prev_l, &prev_r);

        if (_spin_enc_l >= _spin_enc_r)
        {
            u = MOTOR_SPIN_SYNC_K * (float)(_spin_enc_l - _spin_enc_r); // 右轮落后
            if (u > MOTOR_SPIN_SYNC_MAX)
                u = MOTOR_SPIN_SYNC_MAX;
            Motor_LeftSpeed(MOTOR_SPIN);
            Motor_RightSpeed(MOTOR_SPIN + u);
        }
        else
        {
            u = MOTOR_SPIN_SYNC_K * (float)(_spin_enc_r - _spin_enc_l); // 左轮落后
            if (u > MOTOR_SPIN_SYNC_MAX)
                u = MOTOR_SPIN_SYNC_MAX;
            Motor_LeftSpeed(MOTOR_SPIN + u);
            Motor_RightSpeed(MOTOR_SPIN);
        }

        if (((HAL_GetTick() - t0) >= MOTOR_SPIN_MS_MIN) &&
            ((_spin_enc_l + _spin_enc_r) >= (uint32_t)MOTOR_SPIN_CNT))
            break;
    }

    if (_spin_cnt_min > 8) // 一次都没采到(count 没更新过)
        _spin_cnt_min = 0;

    dt = HAL_GetTick() - t0;
    _spin_extra = (dt > MOTOR_SPIN_MS_MIN) ? (dt - MOTOR_SPIN_MS_MIN) : 0;

    Motor_Stop();
}

void Motor_SpinGetDiag(uint32_t *enc_l, uint32_t *enc_r, uint8_t *cnt_min, uint8_t *cnt_max, uint32_t *extra_ms)
{
    if (enc_l != 0)
        *enc_l = _spin_enc_l;
    if (enc_r != 0)
        *enc_r = _spin_enc_r;
    if (cnt_min != 0)
        *cnt_min = _spin_cnt_min;
    if (cnt_max != 0)
        *cnt_max = _spin_cnt_max;
    if (extra_ms != 0)
        *extra_ms = _spin_extra;
}

// 转弯后停顿：车停住不动，但持续读灰度 → 让 pos 低通滤波与 err_old 收敛到"转向后"的真实值
// 这样紧接着的对线/PID 第一拍就是正确偏差，不会拿转弯前的旧值去甩一下
static void Motor_TurnPause(void)
{
    float pos = 0.0f;
    uint8_t count = 0;
    uint32_t t0;

    Motor_Stop(); // SpinFixed 里已停过，这里再停一次保证停顿期间真的不动

    t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 < MOTOR_TURN_PAUSE_MS)
    {
        Gray_toPos(&pos, &count);   // 只为让滤波收敛，不驱动电机
        Motor_TraceSample(pos, count); // 回放能看到"停下这 1 秒探头到底看到了什么"
        HAL_Delay(5);
    }
}

void Motor_TurnControl(int8_t dir, int8_t forward)
{
    float pos = 0.0f;
    float u;
    uint8_t count = 0;
    uint32_t t_start;

    if (forward)
    {
        Motor_FixLenControl(MOTOR_GRAY_SPACING);
    }

    Motor_Stop();

    while (dir != 0)
    {
        // 起转前先停稳：把上一段的前冲惯性放掉，否则一给电就"甩"，容易转过头/脱线
        Motor_Stop();
        HAL_Delay(MOTOR_TURN_SETTLE_MS);

        // 转到下一路径分支：原地自转约90度(两轮反向，编码器闭环定角)
        Motor_TraceMark(TRACE_TAG_SPIN);
        Motor_SpinFixed(dir < 0);
        Motor_TraceMark(TRACE_TAG_ALIGN);

        // 每个转弯处都停一下(默认 1s)：等车停稳、灰度滤波收敛后再交给对线 PID
        Motor_TurnPause();

        dir = dir > 0 ? dir - 1 : dir + 1;

        // 保守对线：只用很小的差速，把 4/5 探头拉到线中央(居中就停)
        // 差速 <= MOTOR_ALIGN_UMAX(0.10) → 转弯半径 >= 27cm，物理上不可能绕圈
        Motor_Forward();
        t_start = HAL_GetTick();

        while (HAL_GetTick() - t_start < MOTOR_ALIGN_MS)
        {
            Gray_toPos(&pos, &count);
            Motor_TraceSample(pos, count);

            if (count == 0) // 完全看不到线：交给进库段
                break;

            if ((pos > -MOTOR_ALIGN_EPS) && (pos < MOTOR_ALIGN_EPS)) // 4/5 已正对线
                break;

            u = MOTOR_ALIGN_KP * pos;

            if (u > MOTOR_ALIGN_UMAX)
                u = MOTOR_ALIGN_UMAX;
            else if (u < -MOTOR_ALIGN_UMAX)
                u = -MOTOR_ALIGN_UMAX;

            Motor_LeftSpeed(MOTOR_ALIGN_BASE + u);
            Motor_RightSpeed(MOTOR_ALIGN_BASE - u);

            HAL_Delay(2);
        }
    }

    Motor_TraceMark(TRACE_TAG_TURN_OUT);
    Motor_Stop();
}

void Motor_Forward(void)
{
    motor_mode = 0;
    Motor_Left_Forward();
    Motor_Right_Forward();
    Motor_PIDReset();
}

void Motor_Backward(void)
{
    motor_mode = 1;
    Motor_Left_Backward();
    Motor_Right_Backward();
    Motor_PIDReset();
}

void Motor_Turn_left(void)
{
    // 原地左转(逆时针)：左轮后退 + 右轮前进
    // 不能用"左轮停转"当支点：PWM=0 时轮子自由滑行，会被右轮推着直走
    Motor_Left_Backward();
    Motor_Right_Forward();

    Motor_LeftSpeed(MOTOR_PIVOT);
    Motor_RightSpeed(MOTOR_PIVOT);
}

void Motor_Turn_right(void)
{
    // 原地右转(顺时针)：左轮前进 + 右轮后退
    Motor_Left_Forward();
    Motor_Right_Backward();

    Motor_LeftSpeed(MOTOR_PIVOT);
    Motor_RightSpeed(MOTOR_PIVOT);
}

void Motor_Stop(void)
{
    Motor_LeftSpeed(0.0f);
    Motor_RightSpeed(0.0f);
    Motor_PIDReset();
}

// ==================== 轨迹记录（黑匣子） ====================
// 只记录、不参与控制：任何一次异常跑完，都能用 K1/K0 翻页看清当时看到了什么、电机收到什么
#define TRACE_ROWS (uint16_t)800
#define TRACE_GAP_MS (uint16_t)20

typedef struct
{
    uint32_t t;   // 相对 Motor_TraceStart() 的毫秒
    int16_t pos;  // pos * 1000
    int16_t u;    // 差速控制量 * 1000
    uint8_t tag;  // 0 = 普通采样，其它 = 阶段标记
    uint8_t cnt;  // 探头计数(255 = 未采集)
} TraceRow_t;

static TraceRow_t _trace[TRACE_ROWS];
static uint16_t _trace_n = 0;
static uint32_t _trace_t0 = 0;
static uint32_t _trace_last = 0;
static uint8_t _trace_on = 0;

static void Motor_TracePush(int16_t pos1000, int16_t u1000, uint8_t tag, uint8_t cnt)
{
    if ((!_trace_on) || (_trace_n >= TRACE_ROWS))
        return;

    _trace[_trace_n].t = HAL_GetTick() - _trace_t0;
    _trace[_trace_n].pos = pos1000;
    _trace[_trace_n].u = u1000;
    _trace[_trace_n].tag = tag;
    _trace[_trace_n].cnt = cnt;
    _trace_n++;
}

void Motor_TraceStart(void)
{
    _trace_n = 0;
    _trace_t0 = HAL_GetTick();
    _trace_last = _trace_t0;
    _trace_on = 1;
}

void Motor_TraceMark(uint8_t tag)
{
    Motor_TracePush(0, 0, tag, 255);
    _trace_last = HAL_GetTick();
}

void Motor_TraceSample(float pos, uint8_t count)
{
    uint32_t now = HAL_GetTick();

    if (!_trace_on)
        return;
    if ((now - _trace_last) < TRACE_GAP_MS)
        return;

    _trace_last = now;
    Motor_TracePush((int16_t)(pos * 1000.0f), (int16_t)(_last_u * 1000.0f), 0, count);
}

float Motor_LastU(void)
{
    return _last_u;
}

// 回放：汇总页 + 自转诊断页 + 时间戳页 + 明细页（K1 下一页 / K0 上一页 / WKUP 退出，60s 无操作自动退出）
//   P0 时长汇总(ms)：SPIN=t6-t5  ALIGN=t7-t6-停顿(转弯后停顿时长)  ENTRY=t9-t8(进库超时退出时用 t10)  FIXLEN=t11-t10
//   P1 自转诊断：这次自转两轮编码器各转了多少(L/R) + 压线数最小/最大 + 补转毫秒(x=)
//   P2 标记 1~8 的时间戳(0.1s)   P3 标记 9~16   P4+ 逐行明细
void Motor_TraceReplay(void)
{
    uint32_t tt[17];
    uint16_t i;
    uint8_t page = 0;
    uint8_t key;
    uint8_t line;
    uint8_t tag;
    uint8_t x;
    int16_t idx;
    uint32_t t_idle;
    uint32_t d_spin;
    uint32_t d_align;
    uint32_t d_entry;
    uint32_t d_fixlen;
    uint32_t t_entry_end;
    uint32_t sp_enc_l;
    uint32_t sp_enc_r;
    uint8_t sp_cnt_min;
    uint8_t sp_cnt_max;
    uint32_t sp_extra;

    if (_trace_n == 0)
        return;

    // 收集每个阶段标记的时间戳
    for (i = 0; i <= 16; i++)
        tt[i] = 0;
    for (i = 0; i < _trace_n; i++)
    {
        if ((_trace[i].tag >= 1) && (_trace[i].tag <= 16))
            tt[_trace[i].tag] = _trace[i].t;
    }

    d_spin   = ((tt[5] != 0) && (tt[6] != 0)) ? (tt[6] - tt[5]) : 0;
    d_align  = ((tt[6] != 0) && (tt[7] != 0)) ? (tt[7] - tt[6]) : 0;
    // ALIGN 段现在固定含"转弯后停顿 MOTOR_TURN_PAUSE_MS"，显示时扣掉，只留真正对线的耗时
    if (d_align != 0)
        d_align = (d_align > MOTOR_TURN_PAUSE_MS) ? (d_align - MOTOR_TURN_PAUSE_MS) : 0;
    // 进库段可能"超时退出"(那条路径不打 LINELOST 标记)，这时用 FIXLEN 标记当结束点。
    // 否则会算出 0，看起来像"根本没进库"，其实是跑满 1200ms 超时的
    t_entry_end = (tt[9] != 0) ? tt[9] : tt[10];
    d_entry  = ((tt[8] != 0) && (t_entry_end >= tt[8])) ? (t_entry_end - tt[8]) : 0;
    d_fixlen = ((tt[10] != 0) && (tt[11] != 0)) ? (tt[11] - tt[10]) : 0;

    Motor_SpinGetDiag(&sp_enc_l, &sp_enc_r, &sp_cnt_min, &sp_cnt_max, &sp_extra);

    idx = (int16_t)(_trace_n - 1);
    t_idle = HAL_GetTick();

    for (;;)
    {
        OLED_Clear();

        if (page == 0) // 时长汇总(ms)
        {
            OLED_ShowString(0, 0, (uint8_t *)"SPIN=");
            OLED_ShowNum(48, 0, d_spin, 5);
            OLED_ShowString(0, 16, (uint8_t *)"ALIGN=");
            OLED_ShowNum(48, 16, d_align, 5);
            OLED_ShowString(0, 32, (uint8_t *)"ENTRY=");
            OLED_ShowNum(48, 32, d_entry, 5);
            OLED_ShowString(0, 48, (uint8_t *)"FIXLEN=");
            OLED_ShowNum(56, 48, d_fixlen, 5);
        }
        else if (page == 1) // 自转诊断：这次自转两轮到底转了多少 + 压线数范围
        {
            OLED_ShowString(0, 0, (uint8_t *)"SPIN ENC");
            OLED_ShowString(0, 16, (uint8_t *)"L=");
            OLED_ShowNum(16, 16, sp_enc_l, 5);
            OLED_ShowString(64, 16, (uint8_t *)"R=");
            OLED_ShowNum(80, 16, sp_enc_r, 5);
            OLED_ShowString(0, 32, (uint8_t *)"cmin=");
            OLED_ShowNum(40, 32, sp_cnt_min, 2);
            OLED_ShowString(0, 48, (uint8_t *)"cmax=");
            OLED_ShowNum(40, 48, sp_cnt_max, 2);
            OLED_ShowString(64, 48, (uint8_t *)"x=");   // 名义时间之外补转的毫秒数
            OLED_ShowNum(80, 48, sp_extra, 3);
        }
        else if (page <= 3) // 时间戳(0.1s)
        {
            for (line = 0; line < 4; line++)
            {
                tag = (page == 2) ? (uint8_t)(1 + line * 2) : (uint8_t)(9 + line * 2);

                x = 0;
                OLED_ShowNum(x, (uint8_t)(line * 16), tag, 2);
                OLED_ShowChar((uint8_t)(x + 16), (uint8_t)(line * 16), (uint8_t)':');
                OLED_ShowNum((uint8_t)(x + 24), (uint8_t)(line * 16), tt[tag] / 10, 4);

                x = 64;
                OLED_ShowNum(x, (uint8_t)(line * 16), (uint8_t)(tag + 1), 2);
                OLED_ShowChar((uint8_t)(x + 16), (uint8_t)(line * 16), (uint8_t)':');
                OLED_ShowNum((uint8_t)(x + 24), (uint8_t)(line * 16), tt[tag + 1] / 10, 4);
            }
        }
        else // 明细
        {
            OLED_ShowString(0, 0, (uint8_t *)"#");
            OLED_ShowNum(8, 0, (uint32_t)idx, 3);
            OLED_ShowString(32, 0, (uint8_t *)"/");
            OLED_ShowNum(40, 0, (uint32_t)_trace_n, 3);
            OLED_ShowString(64, 0, (uint8_t *)"t=");
            OLED_ShowNum(80, 0, _trace[idx].t, 5);

            OLED_ShowString(0, 16, (uint8_t *)"tag=");
            OLED_ShowNum(32, 16, _trace[idx].tag, 2);
            OLED_ShowString(56, 16, (uint8_t *)"c=");
            OLED_ShowNum(72, 16, _trace[idx].cnt, 2);

            OLED_ShowString(0, 32, (uint8_t *)"pos=");
            OLED_ShowChar(32, 32, (uint8_t)((_trace[idx].pos < 0) ? (char)'-' : (char)'+'));
            OLED_ShowNum(40, 32, (uint32_t)((_trace[idx].pos < 0) ? -(int32_t)_trace[idx].pos : (int32_t)_trace[idx].pos), 3);
            OLED_ShowString(64, 32, (uint8_t *)"u=");
            OLED_ShowChar(80, 32, (uint8_t)((_trace[idx].u < 0) ? (char)'-' : (char)'+'));
            OLED_ShowNum(88, 32, (uint32_t)((_trace[idx].u < 0) ? -(int32_t)_trace[idx].u : (int32_t)_trace[idx].u), 3);

            OLED_ShowString(0, 48, (uint8_t *)"K1> K0< WK:quit");
        }

        OLED_Refresh();

        for (;;)
        {
            key = Key_Scan();

            if ((key & KEY_WKUP_Scan) != 0)
                return;

            if ((key & KEY1_Scan) != 0)
            {
                if (page < 4) // 0=汇总 1=自转诊断 2/3=时间戳 4+=明细
                    page++;
                else if (idx < (int16_t)(_trace_n - 1))
                    idx++;
                t_idle = HAL_GetTick();
                break;
            }

            if ((key & KEY0_Scan) != 0)
            {
                if (page >= 4) // 明细页往前翻；翻到头退回时间戳页
                {
                    if (idx > 0)
                        idx--;
                    else
                        page = 3;
                }
                else if (page > 0)
                {
                    page--;
                }
                t_idle = HAL_GetTick();
                break;
            }

            if ((HAL_GetTick() - t_idle) > 60000)
                return;

            HAL_Delay(5);
        }
    }
}
