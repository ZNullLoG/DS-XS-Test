#include "main.h"
#include "menu.h"
#include "led.h"
#include "motor_path_find.h"

// 任务一用：进库停稳后是否直接结束(不再 5s / 出库)
static uint8_t g_stop_after_park = 0;

void item0(void)
{
    uint8_t P = 0;            // 位置参数，范围 0~8, 单数左，双数右
    float pos;                // 质心偏移量
    uint8_t count;            // 探头计数值
    uint8_t key = Key_Scan(); // 按键值
    uint32_t t_recover;       // 找回主线的超时计时
    uint32_t t_cross;         // 穿过岔路口粗线区的超时计时
    uint8_t rows;             // 需要经过的分叉口行数
    uint8_t seen;             // 进库时是否已经看到过线
    uint8_t lost;             // 连续"线头"计数

    OLED_ShowString(16, 48, "P:0 //////");
    OLED_Refresh();

    // 输入停车位置，按下 WKUP 键确认
    while (!(key & KEY_WKUP_Scan))
    {
        if (key & KEY1_Scan)
        {
            P++;
            if (P > 8)
                P = 1;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        if (key & KEY0_Scan)
        {
            P--;
            if (P > 8)
                P = 8;
            OLED_ShowNum(32, 48, P, 1);
            OLED_Refresh();
        }
        key = Key_Scan();
    }

    LED2_ON();
    HAL_Delay(6000 - 1); // 延时启动
    Motor_TraceStart();
    Motor_TraceMark(TRACE_TAG_GO);
    LED2_OFF();

    // 车位号换算：需要经过的分叉口行数 = ceil(P/2)
    // P=1,2 -> 第1行；P=3,4 -> 第2行；P=5,6 -> 第3行 ...
    // 未选择车位(P=0)时默认按 P=1 处理，否则 rows=0 会在起跑线处直接转向
    if (P == 0)
        P = 1;

    rows = (P + 1) / 2;

    // 主道行驶
    Motor_Forward();
    Motor_LeaveStartLine(); // 先驶离起跑线，避免把粗线误判为分叉口
    Motor_TraceMark(TRACE_TAG_LEAVE);
    while (rows > 0)
    {
        Gray_toPos(&pos, &count);

        // 分叉口，仅计数一次
        if (count > Gray_MAX)
        {
            rows--;
            Motor_TraceMark(TRACE_TAG_FORK);

            // 必须等车完全穿过岔路口粗线区(探头<=2)才允许下一次计数，
            // 否则同一个岔路口会被数两次，导致少走一行/提前转向
            t_cross = HAL_GetTick();
            while ((count > 2) && (HAL_GetTick() - t_cross < MOTOR_CROSS_MS))
            {
                Gray_toPos(&pos, &count);
                Motor_PosPIDControl(pos); // pos 为 0 → 两轮同速直行
            }

            continue; // 重新读取传感器，避免用旧 pos 再纠偏
        }

        Motor_PosPIDControl(pos);
        Motor_TraceSample(pos, count);
    }

    Motor_TraceMark(TRACE_TAG_TURN_IN);

    // 转向：奇数车位在左侧，偶数车位在右侧
    if ((P & 0x01) != 0)
    {
        Motor_TurnControl(-1, 1);
    }
    else
    {
        Motor_TurnControl(1, 1);
    }

    // 进库第一步：沿车库前的线巡线，直到"完全看不见线"
    // 线还在(count>=1)就继续跟；只压到1个探头时直行，避免满偏纠偏把车带偏
    Motor_TraceMark(TRACE_TAG_ENTRY);

    Motor_Forward();
    lost = 0;
    seen = 0;
    t_recover = HAL_GetTick();
    while (HAL_GetTick() - t_recover < MOTOR_ENTRY_MS)
    {
        Gray_toPos(&pos, &count);

        Motor_TraceSample(pos, count);

        if (count == 0) // 完全看不到线
        {
            // 还没看到过线 → 直行找线；看到过又丢了 → 计数判"线到头"
            if ((seen != 0) && (++lost >= MOTOR_ENTRY_LOST))
            {
                Motor_TraceMark(TRACE_TAG_LINELOST);
                break;
            }

            // 找了 MOTOR_ENTRY_SEARCH_MS 还是看不到 → 放弃(说明转向/位置不对)
            if ((seen == 0) && ((HAL_GetTick() - t_recover) > MOTOR_ENTRY_SEARCH_MS))
            {
                Motor_TraceMark(TRACE_TAG_LINELOST);
                break;
            }

            Motor_LeftSpeed(MOTOR_BASE); // 直行找线
            Motor_RightSpeed(MOTOR_BASE);
        }
        else
        {
            seen = 1;
            lost = 0;

            if (count <= 1)
            {
                Motor_LeftSpeed(MOTOR_BASE); // 线头：直行，不做纠偏
                Motor_RightSpeed(MOTOR_BASE);
            }
            else
            {
                Motor_PosPIDControl(pos); // 正常巡线(含对中)
            }
        }

        HAL_Delay(2);
    }

    // 进库第二步：看不见线之后，再直走固定长度 → 停在车库中心
    Motor_TraceMark(TRACE_TAG_FIXLEN);
    Motor_FixLenControl(MOTOR_GARAGE_LEN);
    Motor_Stop();
    Motor_TraceMark(TRACE_TAG_PARK);

    // 任务一(基本要求1)：停稳即结束，不做 5s 停留与出库
    if (g_stop_after_park != 0)
    {
        Motor_TraceReplay();
        return;
    }

    // 停车5s
    LED3_ON();
    HAL_Delay(5000 - 1);
    LED3_OFF();

    Motor_TraceMark(TRACE_TAG_BACK);

    // 回到主道
    Motor_Backward();
    Motor_TraceMark(TRACE_TAG_RECOVER);
    Motor_FixLenControl(MOTOR_GRAY_SPACING); // 后退一个灰度-轮胎距离
    // 后退到分叉口：不要用旧偏差纠偏(否则会打转)，但必须按编码器同步两轮，
    // 否则开环直行会越退越偏，看起来就是"倒车打圈"
    Motor_StraightSync(MOTOR_BASE, MOTOR_RECOVER_MS, 2);

    Motor_TraceMark(TRACE_TAG_TURN2);

    // 转向(返回主道，方向与进库时相反)
    if ((P & 0x01) != 0)
    {
        Motor_TurnControl(1, 1);
    }
    else
    {
        Motor_TurnControl(-1, 1);
    }

    Motor_TraceMark(TRACE_TAG_FINAL);

    // 主道行驶：丢线直行找回，到达分叉口/终点即停(带超时)
    Motor_Forward();
    t_recover = HAL_GetTick();
    while (HAL_GetTick() - t_recover < MOTOR_FINAL_MS)
    {
        Gray_toPos(&pos, &count);
        Motor_TraceSample(pos, count);

        if (count >= Gray_MAX)
            break;

        if ((count <= 1) || (pos > MOTOR_POS_LIMIT) || (pos < -MOTOR_POS_LIMIT))
        {
            Motor_LeftSpeed(MOTOR_BASE); // 丢线/偏差过大：直行
            Motor_RightSpeed(MOTOR_BASE);
        }
        else
        {
            Motor_PosPIDControl(pos);
        }

        HAL_Delay(2);
    }

    // 停车
    Motor_Stop();
    Motor_TraceMark(TRACE_TAG_END);

    // 黑匣子回放：K1 下一页 / K0 上一页 / WKUP 退出(60s 无操作自动退出)
    Motor_TraceReplay();
}

// 基本要求(1)：指定 1~6 号车库停车(30s 内)
// 与 item0() 完全同一条流程，只是进库停稳后立即结束
void item_task1(void)
{
    g_stop_after_park = 1;
    item0();
    g_stop_after_park = 0;
}
