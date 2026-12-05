#include "ultrasonic_distance.h"
#include "us.h"

static float *volatile distanceL; // 左距离写入目标
static float *volatile distanceR; // 右距离写入目标

static uint8_t left_req;  // 左测距请求
static uint8_t right_req; // 右测距请求

// 捕获状态：已触发且已捕获到上升沿后，下降沿才算一次有效回波
static volatile uint8_t left_busy;
static volatile uint8_t right_busy;
static volatile uint8_t left_rise_valid;
static volatile uint8_t right_rise_valid;
static volatile uint16_t left_rise;
static volatile uint16_t right_rise;

static uint64_t last_left_us;  // 左上一次触发时刻
static uint64_t last_right_us; // 右上一次触发时刻

void USD_Init(void)
{
    // 触发脚先拉低，保证初始化期间不会持续发射
    HAL_GPIO_WritePin(USDL_Trig_GPIO_Port, USDL_Trig_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(USDR_Trig_GPIO_Port, USDR_Trig_Pin, GPIO_PIN_RESET);

    // 回波输入数字滤波：fDTS/32、8 个采样点(约 1.5us)，抑制电机与长线噪声
    Echo_USD.Instance->CCMR1 |= (15u << 4) | (15u << 12); // IC1F、IC2F
    Echo_USD.Instance->CCMR2 |= (15u << 4) | (15u << 12); // IC3F、IC4F

    HAL_TIM_Base_Start(&Echo_USD);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_1);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_2);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_3);
    HAL_TIM_IC_Start_IT(&Echo_USD, TIM_CHANNEL_4);
}

// 产生一次完整的触发脉冲：先清零计数，再拉高，固定脉宽后拉低
static void USD_Trigger(GPIO_TypeDef *port, uint16_t pin)
{
    __HAL_TIM_CLEAR_FLAG(&Echo_USD, TIM_FLAG_UPDATE);
    __HAL_TIM_SET_COUNTER(&Echo_USD, 0);

    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);
    UsDelay(USD_TRIG_PULSE_US);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);
}

// 保证同一路两次触发之间留出足够间隔
static void USD_WaitInterval(uint64_t last_us)
{
#if (USD_MIN_INTERVAL_US > 0)
    uint64_t dt = Us_Get() - last_us;

    if (dt < USD_MIN_INTERVAL_US)
    {
        uint32_t wait = (uint32_t)(USD_MIN_INTERVAL_US - dt);
        if (wait > 0xFFFFu)
            wait = 0xFFFFu; // UsDelay 单次上限
        UsDelay((uint16_t)wait);
    }
#endif
}

// 等待某一路测量结束或超时
static void USD_WaitDone(volatile uint8_t *busy, uint32_t timeout_us)
{
    uint64_t start = Us_Get();

    while (*busy && (Us_Get() - start) < timeout_us)
    {
        __NOP();
    }
}

void USD_Start(void)
{
    if (left_req && right_req)
    {
        // 左右轮流触发：两个 40kHz 换能器同时工作会互相收到对方的脉冲
        left_req = 0;
        USD_WaitInterval(last_left_us);
        left_busy = 1;
        left_rise_valid = 0;
        USD_Trigger(USDL_Trig_GPIO_Port, USDL_Trig_Pin);
        last_left_us = Us_Get();

        // 等左侧测完再触发右侧，避免串扰
        USD_WaitDone(&left_busy, USD_MEASURE_TIMEOUT_US);
        if (left_busy) // 超时：放弃本次测量，避免迟到回波写入已失效的变量
        {
            left_busy = 0;
            distanceL = NULL;
        }

        right_req = 0;
        USD_WaitInterval(last_right_us);
        right_busy = 1;
        right_rise_valid = 0;
        USD_Trigger(USDR_Trig_GPIO_Port, USDR_Trig_Pin);
        last_right_us = Us_Get();
    }
    else if (left_req)
    {
        left_req = 0;
        USD_WaitInterval(last_left_us);
        left_busy = 1;
        left_rise_valid = 0;
        USD_Trigger(USDL_Trig_GPIO_Port, USDL_Trig_Pin);
        last_left_us = Us_Get();
    }
    else if (right_req)
    {
        right_req = 0;
        USD_WaitInterval(last_right_us);
        right_busy = 1;
        right_rise_valid = 0;
        USD_Trigger(USDR_Trig_GPIO_Port, USDR_Trig_Pin);
        last_right_us = Us_Get();
    }
}

void USD_L(float *distance)
{
    if (distance == NULL)
        return;

    // 只登记请求，不在这里拉高 TRIG；即使调用方忘记 USD_Start 也不会持续发射
    *distance = -1.0f;
    distanceL = distance;
    left_req = 1;
    left_busy = 0;
    left_rise_valid = 0;
}

void USD_R(float *distance)
{
    if (distance == NULL)
        return;

    *distance = -1.0f;
    distanceR = distance;
    right_req = 1;
    right_busy = 0;
    right_rise_valid = 0;
}

void USD_TIM_IC_CaptureCallback(TIM_HandleTypeDef *htim)
{
    uint16_t width;

    if (htim->Instance != Echo_USD.Instance)
        return;

    switch (htim->Channel)
    {
    case HAL_TIM_ACTIVE_CHANNEL_1: // 左回波上升沿
        if (left_busy)
        {
            left_rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_1);
            left_rise_valid = 1;
        }
        break;

    case HAL_TIM_ACTIVE_CHANNEL_2: // 左回波下降沿
        if (left_busy && left_rise_valid)
        {
            left_busy = 0;
            left_rise_valid = 0;
            // 16位计数器回绕由无符号减法自动处理
            width = (uint16_t)(HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_2) - left_rise);
            if (width <= USD_MAX_ECHO_TICKS && distanceL != NULL)
                *distanceL = (float)width * USD_SPEED / 20000.0f;
            distanceL = NULL; // 测量结束，避免后续回波写入已失效的变量
        }
        break;

    case HAL_TIM_ACTIVE_CHANNEL_3: // 右回波上升沿
        if (right_busy)
        {
            right_rise = HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_3);
            right_rise_valid = 1;
        }
        break;

    case HAL_TIM_ACTIVE_CHANNEL_4: // 右回波下降沿
        if (right_busy && right_rise_valid)
        {
            right_busy = 0;
            right_rise_valid = 0;
            width = (uint16_t)(HAL_TIM_ReadCapturedValue(htim, TIM_CHANNEL_4) - right_rise);
            if (width <= USD_MAX_ECHO_TICKS && distanceR != NULL)
                *distanceR = (float)width * USD_SPEED / 20000.0f;
            distanceR = NULL;
        }
        break;

    default:
        break;
    }
}

