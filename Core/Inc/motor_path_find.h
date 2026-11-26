#ifndef __MOTOR_PATH_FIND_H
#define __MOTOR_PATH_FIND_H

#include "main.h"
#include "motor.h"
#include "gray_8way.h"
#include "PID.h"

#define MOTOR_BASE (float)0.45                 // 电机基础速度(0.50 太快PID抖 / 0.40 过不了摩擦，取中)
#define MOTOR_TURN_L (float)0.8                // 左电机转弯速度(start.h 测试用)
#define MOTOR_TURN_R (float)0.4                // 右电机转弯速度(start.h 测试用)
#define MOTOR_PIVOT (float)0.55                // 原地转向时两轮速度(tank turn 两轮反向)
#define MOTOR_GRAY_SPACING (float)(15.0 - 6.5) // 电机与灰度传感器距离(cm)
#define MOTOR_ENCODER_LEN (float)1.90          // 编码器对应的轮胎半径(cm)：实测直径3.8cm

// 巡线差速控制
// 差速上限不能太大：内轮一慢转弯半径就只剩十几厘米，看起来就是原地绕圈
#define MOTOR_POS_UMAX (float)0.13         // 巡线差速修正上限(随基速等比：0.12×0.45/0.40 → 半径不变)
#define MOTOR_POS_LIMIT (float)0.60        // abs(pos)超过此值不再纠偏(改为直行)

// 转向后的"保守对线"：只用很小的差速，把 4/5 探头拉到线中央后直走
// 差速 <= 0.10 时转弯半径 >= 27cm，物理上不可能绕圈
#define MOTOR_ALIGN_BASE (float)0.40       // 对线时双轮基础速度(0.35 过不了摩擦，带不动)
#define MOTOR_ALIGN_KP (float)0.30         // 对线差速增益
#define MOTOR_ALIGN_UMAX (float)0.10       // 对线差速上限
#define MOTOR_ALIGN_EPS (float)0.10        // abs(pos)小于此值 = 4/5 探头正对线(已居中)
#define MOTOR_ALIGN_MS (uint32_t)700       // 对线最长时间(ms)

// 转弯后停顿：自转结束 → 先停 MOTOR_TURN_PAUSE_MS 再进对线/PID
// 停顿期间车不动，但持续读灰度，让 pos 的一阶低通(GRAY_ALPHA=0.875)收敛到转向后的真实偏差，
// 否则对线 PID 前几拍拿的是转弯前的旧 pos，会出现"转过之后又甩一下/对不上线"
#define MOTOR_TURN_PAUSE_MS (uint32_t)1000 // 每个转弯处的停顿时长(ms)

// 防绕圈看门狗
// 关键：只在"输出已饱和"时才计时。正常纠偏(pos=0.4 时 u=0.13)不算失控，
// 否则会把正常转向也强行打断，车会"一直直行、不会转弯"
#define MOTOR_ANTISPIN_MS (uint32_t)700    // 输出持续饱和超过此时间判定失控
#define MOTOR_ANTISPIN_LEVEL (float)0.95f  // "饱和"判定比例(乘以 MOTOR_POS_UMAX)
#define MOTOR_ANTISPIN_RESET (float)0.40f  // 回落到此比例以下才重新计时(迟滞)

// 定长控制：以时间为基准，编码器只做两轮同步
// 编码器"每圈脉冲数"未标定(52 很可能是电机轴一圈脉冲，轮子一圈还要乘减速比)
// 注意：MOTOR_LEN_BASE 与 MOTOR_CM_PER_SEC 是一对，改一个要按比例改另一个
#define MOTOR_LEN_BASE (float)0.35              // 定长前进基础速度(与 CM_PER_SEC 成对，已标定，别单独改)
#define MOTOR_LEN_UMAX (float)0.08              // 定长前进左右同步修正上限
#define MOTOR_CM_PER_SEC (float)12.0            // MOTOR_LEN_BASE 下的实际速度(cm/s)：已按 8.5cm 标定
#define MOTOR_LEN_MS_MAX_RATIO (float)1.6f      // 实际耗时上限比例(编码器迟迟不到位时)
#define MOTOR_LEN_PERIOD_MS (uint32_t)5         // 定长前进采样周期(ms)
#define MOTOR_LEN_ERR_ALPHA (float)0.25f        // 同步误差低通系数
#define MOTOR_LEN_SYNC_SCALE (float)20.0f       // 左右计数差归一化尺度(计数)

// 转向控制：原地自转(两轮反向驱动)，用【固定时间】定90度(人工标定)
// 为什么不用"试探/自学习"：试探结论受随机误差影响，同样输入可能得出不同结果，
// 项目不确定性太大。这里只保留一个可测、可调的时间量，行为完全确定、可复现。
// 自转：按"编码器计数"闭环定角（不再靠时间，电压/摩擦/阻力变了角度也不变）
// 实测数据(占空比0.80、187ms)：L=84 R=43，两轮计数之和 127 ≈ 93°  →  90° ≈ 123 计数
//   注意 L/R 差 2 倍：车其实在"绕右轮甩"，转动中会横移，转完就脱线 →
//   所以自转期间要用两轮进度差做差速修正，让车真正绕车体中心转
#define MOTOR_SPIN (float)0.70                  // 自转两轮基础占空比(0.80 太猛容易甩出线)
#define MOTOR_SPIN_CNT (uint16_t)123            // 转90°所需"两轮计数之和"：转不够加大、转过头减小
#define MOTOR_SPIN_SYNC_K (float)0.0020f        // 两轮进度差 → 给"落后轮"的加速量系数
#define MOTOR_SPIN_SYNC_MAX (float)0.15f        // 加速上限(只加不减，避免领先轮被降速后掉进静摩擦死区)
#define MOTOR_SPIN_MS_MIN (uint32_t)100         // 最短自转时间(防止计数噪声导致一上来就退出)
#define MOTOR_SPIN_MS_MAX (uint32_t)220         // 兜底上限(时间): 0.70 占空比下 220ms ≈ 100°，防止卡住时一路转到掉头
#define MOTOR_TURN_SETTLE_MS (uint32_t)250      // 自转前停稳时间(消除上一段的前冲惯性，转动更干净)
#define MOTOR_SPIN_INVERT (0)                   // 若"命令左转、实际右转"，把这里改成 1
#define MOTOR_SPIN_SAMPLE_MS (uint32_t)10       // 自转过程中每 10ms 采样一次(回放可算转角)
#define MOTOR_SPIN_MAX_ANGLE (float)130.0f      // 仅注释用：单次自转的期望上限(度)

// 进库/起步
#define MOTOR_CROSS_MS (uint32_t)600       // 穿过岔路口粗线区的最长等待(ms)
#define MOTOR_ENTRY_MS (uint32_t)1200      // 进库阶段(找线+巡线)总时间上限(ms)
#define MOTOR_ENTRY_SEARCH_MS (uint32_t)500 // 转完还没看到线时，最多直行找线这么久(ms)
#define MOTOR_ENTRY_LOST (uint8_t)3        // 连续N次完全丢线(count==0)才算线到头
#define MOTOR_GARAGE_LEN (float)11.5       // 丢线后再直走的距离(cm)：调这个让车停在车库中心(实测 8.5 太浅 → 加深 +3cm)
#define MOTOR_RECOVER_MS (uint32_t)2000    // 回主道找线的超时(ms)
#define MOTOR_FINAL_MS (uint32_t)8000      // 回主道后驶向分叉口/终点的超时(ms)
#define MOTOR_START_MS (uint32_t)1500      // 驶离起跑线超时(ms)

// 电机寻路初始化
void Motor_PathFind_Init(PID_t *pid_left, PID_t *pid_right);

// 电机Pos-PID自动控制
// pos > 0：黑线偏右，向右修正
// pos < 0：黑线偏左，向左修正
void Motor_PosPIDControl(float pos);

// 电机定长控制模式
// len 前进指定长度(单位：cm)
// 建议先使用 Motor_PosPIDControl() 进行误差校准
// 为保证精度和灵活性，需手动选择方向，将会自动停止
void Motor_FixLenControl(float len);

// 开环直行 + 编码器同步（方向保持调用前的设置，前进/后退都可用）
// 用于"要直着走、但停下条件由传感器决定"的段（例如出库倒车回主道）
// base     基础速度（0.0~1.0）
// ms       最长时间
// stop_cnt 探头压线数达到此值就提前结束（0 = 不检查）
// return   1 = 因 stop_cnt 提前结束；0 = 走满 ms
// 说明：不做距离计算，只保证两轮走得一样多，避免开环直行越走越偏（倒车时看起来像"打圈"）
uint8_t Motor_StraightSync(float base, uint32_t ms, uint8_t stop_cnt);

// 电机转向自动控制
// 自动停止
// dir 转向要经过的分叉口分支
// dir<0: 左转, dir>0: 右转
// forward 是否进行前进校准(先前进一段距离再转弯)
// 例如 0: 直行 1: 转向后遇到的第一分支 2:...
void Motor_TurnControl(int8_t dir, int8_t forward);

// 起步防误判：先驶离起跑线/终点线，避免把粗线当成第一个分叉口
// 调用前需已执行 Motor_Forward()
void Motor_LeaveStartLine(void);

// 电机前进控制模式
void Motor_Forward(void);

// 电机后退控制模式
void Motor_Backward(void);

// 电机转向控制（左）：原地逆时针自转(两轮反向)，保持到手动停止
void Motor_Turn_left(void);

// 电机转向控制（右）：原地顺时针自转(两轮反向)，保持到手动停止
void Motor_Turn_right(void);

// 电机停止
// 会保持原方向
void Motor_Stop(void);

// ==================== 轨迹记录（黑匣子） ====================
// 用法：Motor_TraceStart() → 运行中 Motor_TraceMark()/Motor_TraceSample() → 结束后 Motor_TraceReplay()
// 容量 800 行(约 16s @20ms)，占用 RAM 约 9.6KB；只记录、不影响控制逻辑
#define TRACE_TAG_GO       1  // 起步
#define TRACE_TAG_LEAVE    2  // 驶离起跑线完成
#define TRACE_TAG_FORK     3  // 计到一个岔路口
#define TRACE_TAG_TURN_IN  4  // 进入转向流程
#define TRACE_TAG_SPIN     5  // 开始自转
#define TRACE_TAG_ALIGN    6  // 开始对线
#define TRACE_TAG_TURN_OUT 7  // 转向+对线结束
#define TRACE_TAG_ENTRY    8  // 进库巡线开始
#define TRACE_TAG_LINELOST 9  // 判定线到头
#define TRACE_TAG_FIXLEN  10  // 开始定长入库
#define TRACE_TAG_PARK    11  // 已停在库里
#define TRACE_TAG_BACK    12  // 倒车出库
#define TRACE_TAG_RECOVER 13  // 找回主道线
#define TRACE_TAG_TURN2   14  // 返程转向
#define TRACE_TAG_FINAL   15  // 驶向终点
#define TRACE_TAG_END     16  // 结束

void Motor_TraceStart(void);                          // 清空并开始记录
void Motor_TraceMark(uint8_t tag);                    // 打一个阶段标记
void Motor_TraceSample(float pos, uint8_t count);     // 采样一行(内部 20ms 限速)
float Motor_LastU(void);                              // 最近一次巡线的差速量
void Motor_TraceReplay(void);                         // 按键翻页回放(K1下一页/K0上一页/WKUP退出)

// 自转诊断：这一次 Motor_SpinFixed() 期间
// enc_l/enc_r 两轮编码器累计变化量(绝对值求和)；cnt_min/cnt_max 探头条压线数的最小/最大值
// extra_ms 超出最短自转时间(MOTOR_SPIN_MS_MIN)的实际自转时长(诊断用，通常 100~300)
// 判读：enc 两边都≈0 → 电机没出力(接线/驱动/电池)；两边都很大但仍没转向 → 打滑/机械卡；
//       只剩一边在涨 → 一个轮子没转(线松/驱动坏)；cnt 范围很宽(如 8→1) → 探头条确实扫过线，车真转了
void Motor_SpinGetDiag(uint32_t *enc_l, uint32_t *enc_r, uint8_t *cnt_min, uint8_t *cnt_max, uint32_t *extra_ms);

#endif /* __MOTOR_PATH_FIND_H */
