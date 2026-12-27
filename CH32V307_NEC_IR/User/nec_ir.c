/********************************** (C) COPYRIGHT *******************************
* File Name          : nec_ir.c
* Description        : VS1838B + TIM2 输入捕获 NEC 解码实现
*
* 数据流：
*   TIM2 CH1 双边沿捕获中断
*       -> NEC_IR_CaptureISR()：now = CCR1；dt = (uint16_t)(now - last)；level = 读 PA0；压 FIFO
*   主循环
*       -> NEC_IR_Poll()：取样本 -> nec_feed_sample() 状态机 -> 校验 -> 事件 FIFO
*       -> 应用层 NEC_IR_GetEvent() 取事件：打印 / 闪灯 / 长按计时
*******************************************************************************/
#include "nec_ir.h"
#include <stdio.h>

/* ============================ 采样 FIFO（ISR 写，主循环读） ============================ */
static volatile nec_sample_t g_sample_fifo[NEC_SAMPLE_FIFO_SIZE];
static volatile uint8_t      g_fifo_head = 0U;          /* 写指针，仅中断修改 */
static volatile uint8_t      g_fifo_tail = 0U;          /* 读指针，仅主循环修改 */
static volatile uint16_t     g_last_capture = 0U;       /* 上一次捕获到的 CCR1（16 位） */
static volatile uint32_t     g_isr_samples = 0U;
static volatile uint32_t     g_isr_overflow = 0U;

/* ============================ 事件 FIFO（主循环内部用） ============================ */
#define NEC_EVENT_FIFO_SIZE     8U
static nec_event_t g_event_fifo[NEC_EVENT_FIFO_SIZE];
static uint8_t     g_evt_head = 0U;
static uint8_t     g_evt_tail = 0U;
static uint32_t    g_evt_drop = 0U;

/* ============================ 解码状态机 ============================ */
typedef enum
{
    NEC_ST_IDLE = 0,        /* 等引导低电平（上升沿样本且 dt≈9000） */
    NEC_ST_LEADER_HIGH,     /* 已见 9 ms 引导低电平，等后面的高电平结束 */
    NEC_ST_BIT_LOW,         /* 等数据位的固定 560 us 低电平结束 */
    NEC_ST_BIT_HIGH         /* 等数据位的高电平结束：560=0，1690=1 */
} nec_state_t;

static nec_state_t g_state = NEC_ST_IDLE;
static uint32_t    g_raw = 0U;          /* 32 位原始数据，按 NEC 发送顺序（每字节 LSB 先发）逐位填入 */
static uint8_t     g_bit_idx = 0U;

static uint8_t     g_have_key = 0U;     /* 是否收到过至少一帧有效帧 */
static uint8_t     g_last_addr = 0U;
static uint8_t     g_last_cmd = 0U;

static uint32_t    g_glitch_cnt = 0U;
static uint32_t    g_frame_ok_cnt = 0U;
static uint32_t    g_repeat_ok_cnt = 0U;
static uint32_t    g_checksum_err_cnt = 0U;
static uint32_t    g_timing_err_cnt = 0U;

/* ============================ 小工具 ============================ */
static uint8_t in_range(uint32_t v, uint32_t lo, uint32_t hi)
{
    return ((v >= lo) && (v <= hi)) ? 1U : 0U;
}

static void nec_emit(nec_event_type_t type, uint8_t addr, uint8_t cmd)
{
    uint8_t next = (uint8_t)((g_evt_head + 1U) % NEC_EVENT_FIFO_SIZE);

    if (next != g_evt_tail)
    {
        g_event_fifo[g_evt_head].type = type;
        g_event_fifo[g_evt_head].addr = addr;
        g_event_fifo[g_evt_head].cmd  = cmd;
        g_evt_head = next;
    }
    else
    {
        g_evt_drop++;
    }
}

/* ============================ 32 位数据校验 ============================
 * NEC 每字节都是 LSB 先发，所以按发送顺序把第 i 位放到 raw 的第 i 位：
 *   raw[ 7: 0] = 地址       raw[15: 8] = 反地址
 *   raw[23:16] = 命令       raw[31:24] = 反命令
 * 校验：地址 ^ 反地址 == 0xFF 且 命令 ^ 反命令 == 0xFF
 * ===================================================================== */
static void nec_check_frame(void)
{
    uint8_t addr     = (uint8_t)(g_raw & 0xFFU);
    uint8_t addr_inv = (uint8_t)((g_raw >> 8) & 0xFFU);
    uint8_t cmd      = (uint8_t)((g_raw >> 16) & 0xFFU);
    uint8_t cmd_inv  = (uint8_t)((g_raw >> 24) & 0xFFU);

    if (((uint8_t)(addr ^ addr_inv) == 0xFFU) && ((uint8_t)(cmd ^ cmd_inv) == 0xFFU))
    {
        g_last_addr = addr;
        g_last_cmd  = cmd;
        g_have_key  = 1U;
        g_frame_ok_cnt++;
        nec_emit(NEC_EVT_FRAME, addr, cmd);
    }
    else
    {
        /* 反码对不上：整帧丢弃，不更新 last_addr/last_cmd，也不闪灯 */
        g_checksum_err_cnt++;
        nec_emit(NEC_EVT_INVALID, addr, cmd);
    }
}

/* ============================ 核心状态机（只在主循环执行） ============================
 * 样本语义：在某个边沿上捕获到时刻 now，dt = 距上一次边沿的时间，level = 边沿之后的电平。
 *   level == 1（上升沿）：刚刚结束了一个持续 dt 的“低电平段”
 *   level == 0（下降沿）：刚刚结束了一个持续 dt 的“高电平段”
 * VS1838B 输出（空闲高）：
 *   空闲高 --下降--> 9000 低 --上升--> 4500/2250 高 --下降--> 560 低 --上升--> 560/1690 高 --下降--> ...
 * ==================================================================================== */
static void nec_feed_sample(uint32_t dt, uint8_t level)
{
    /* 1) 毛刺过滤：NEC 最短的有效段是 560 us，短于 300 us 一律丢弃 */
    if (dt < NEC_T_GLITCH_US)
    {
        g_glitch_cnt++;
        return;
    }

    /* 2) 任意状态下，只要完整收到“引导低电平”（上升沿结束、dt≈9000），就重新同步到引导码之后。
     *    这样即使前面因为干扰丢了状态，也能在下一帧立刻恢复，不会一直卡死。 */
    if ((level == 1U) && in_range(dt, NEC_T_LEADER_LOW_MIN, NEC_T_LEADER_LOW_MAX))
    {
        g_state = NEC_ST_LEADER_HIGH;
        return;
    }

    switch (g_state)
    {
        case NEC_ST_IDLE:
            /* 空闲高电平或零散脉冲的结束，不关心；等下一次引导低电平 */
            break;

        case NEC_ST_LEADER_HIGH:
            if (level == 1U)
            {
                /* 还没等到高电平结束，又来了一个非引导的低电平段：判为杂波 */
                g_state = NEC_ST_IDLE;
                break;
            }
            if (in_range(dt, NEC_T_LEADER_HIGH_MIN, NEC_T_LEADER_HIGH_MAX))
            {
                /* 正常帧引导码之后：准备收 32 位数据 */
                g_raw = 0U;
                g_bit_idx = 0U;
                g_state = NEC_ST_BIT_LOW;
            }
            else if (in_range(dt, NEC_T_REPEAT_HIGH_MIN, NEC_T_REPEAT_HIGH_MAX))
            {
                /* 重复码：只续活按键，沿用上次 addr/cmd，不覆盖 */
                if (g_have_key)
                {
                    g_repeat_ok_cnt++;
                    nec_emit(NEC_EVT_REPEAT, g_last_addr, g_last_cmd);
                }
                g_state = NEC_ST_IDLE;
            }
            else
            {
                g_timing_err_cnt++;
                g_state = NEC_ST_IDLE;
            }
            break;

        case NEC_ST_BIT_LOW:
            if (level != 1U)
            {
                g_timing_err_cnt++;
                g_state = NEC_ST_IDLE;
                break;
            }
            if (in_range(dt, NEC_T_BIT_LOW_MIN, NEC_T_BIT_LOW_MAX))
            {
                g_state = NEC_ST_BIT_HIGH;
            }
            else
            {
                g_timing_err_cnt++;
                g_state = NEC_ST_IDLE;
            }
            break;

        case NEC_ST_BIT_HIGH:
            if (level != 0U)
            {
                g_timing_err_cnt++;
                g_state = NEC_ST_IDLE;
                break;
            }
            if (in_range(dt, NEC_T_BIT0_HIGH_MIN, NEC_T_BIT0_HIGH_MAX))
            {
                /* bit 0：不置位 */
            }
            else if (in_range(dt, NEC_T_BIT1_HIGH_MIN, NEC_T_BIT1_HIGH_MAX))
            {
                g_raw |= ((uint32_t)1U << g_bit_idx);
            }
            else
            {
                g_timing_err_cnt++;
                g_state = NEC_ST_IDLE;
                break;
            }

            g_bit_idx++;
            if (g_bit_idx >= 32U)
            {
                nec_check_frame();
                g_state = NEC_ST_IDLE;
            }
            else
            {
                g_state = NEC_ST_BIT_LOW;
            }
            break;

        default:
            g_state = NEC_ST_IDLE;
            break;
    }
}

/* ============================ 初始化：PA0 + TIM2_CH1 双边沿捕获 ============================ */
void NEC_IR_Init(void)
{
    GPIO_InitTypeDef        gpio = {0};
    TIM_TimeBaseInitTypeDef tb = {0};
    TIM_ICInitTypeDef       ic = {0};
    NVIC_InitTypeDef        nvic = {0};

    g_fifo_head = 0U;
    g_fifo_tail = 0U;
    g_evt_head = 0U;
    g_evt_tail = 0U;
    g_state = NEC_ST_IDLE;
    g_raw = 0U;
    g_bit_idx = 0U;
    g_have_key = 0U;

    RCC_APB2PeriphClockCmd(NEC_GPIO_CLK, ENABLE);
    RCC_APB1PeriphClockCmd(NEC_TIM_CLK, ENABLE);

    /* PA0：浮空输入即可（VS1838B 输出为推挽，空闲高、有载波拉低） */
    gpio.GPIO_Pin   = NEC_GPIO_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_IN_FLOATING;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(NEC_GPIO_PORT, &gpio);

    /* TIM2：1 MHz 计数，16 位满量程 65535 us，靠无符号回绕差求 dt */
    tb.TIM_Prescaler         = NEC_TIM_PSC;
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 0xFFFFU;
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(NEC_TIM, &tb);

    /* CH1 直连 TI1，双边沿捕获（CH32 的 BothEdge = CC1P|CC1NP = 0x000A） */
    ic.TIM_Channel     = TIM_Channel_1;
    ic.TIM_ICPolarity  = TIM_ICPolarity_BothEdge;
    ic.TIM_ICSelection = TIM_ICSelection_DirectTI;
    ic.TIM_ICPrescaler = TIM_ICPSC_DIV1;
    ic.TIM_ICFilter    = 0x0FU;         /* fDTS/32, N=8：约 2.7 us 数字滤波，远小于 560 us 脉宽 */
    TIM_ICInit(NEC_TIM, &ic);

    TIM_ClearITPendingBit(NEC_TIM, TIM_IT_CC1);
    TIM_ITConfig(NEC_TIM, TIM_IT_CC1, ENABLE);

    /* 捕获中断最高优先级：边沿间隔最小 560 us，绝不能因别的中断关中断过久丢边沿 */
    nvic.NVIC_IRQChannel                   = NEC_TIM_IRQN;
    nvic.NVIC_IRQChannelPreemptionPriority = 0U;
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    g_last_capture = (uint16_t)TIM_GetCounter(NEC_TIM);
    TIM_Cmd(NEC_TIM, ENABLE);
}

/* ============================ 捕获中断：只算 dt、读电平、入 FIFO ============================ */
void NEC_IR_CaptureISR(void)
{
    uint16_t now;
    uint16_t dt;
    uint8_t  level;
    uint8_t  next;

    if (TIM_GetITStatus(NEC_TIM, TIM_IT_CC1) == RESET)
    {
        return;
    }
    TIM_ClearITPendingBit(NEC_TIM, TIM_IT_CC1);

    now = TIM_GetCapture1(NEC_TIM);
    dt  = (uint16_t)(now - g_last_capture);     /* 16 位模 2^16 差值；相邻边沿 < 65.536 ms，结果正确 */
    g_last_capture = now;

    /* 边沿之后的电平：上升沿=1（低电平段结束）；下降沿=0（高电平段结束） */
    level = ((NEC_GPIO_PORT->INDR & NEC_GPIO_PIN) != 0U) ? 1U : 0U;

    next = (uint8_t)((g_fifo_head + 1U) & NEC_SAMPLE_FIFO_MASK);
    if (next != g_fifo_tail)
    {
        g_sample_fifo[g_fifo_head].dt_us = (uint32_t)dt;
        g_sample_fifo[g_fifo_head].level = level;
        g_fifo_head = next;
        g_isr_samples++;
    }
    else
    {
        g_isr_overflow++;                       /* 主循环被长时间阻塞才会走到这里 */
    }
}

/* ============================ 主循环：消费 FIFO，驱动状态机 ============================ */
void NEC_IR_Poll(void)
{
    uint32_t   dt;
    uint8_t    level;

    while (g_fifo_tail != g_fifo_head)
    {
        dt    = g_sample_fifo[g_fifo_tail].dt_us;
        level = g_sample_fifo[g_fifo_tail].level;
        g_fifo_tail = (uint8_t)((g_fifo_tail + 1U) & NEC_SAMPLE_FIFO_MASK);

#if (NEC_RAW_TRACE != 0)
        printf("[RAW] dt=%lu level=%u\r\n", (unsigned long)dt, (unsigned)level);
#endif
        nec_feed_sample(dt, level);
    }
}

uint8_t NEC_IR_GetEvent(nec_event_t *ev)
{
    if (g_evt_tail == g_evt_head)
    {
        return 0U;
    }
    *ev = g_event_fifo[g_evt_tail];
    g_evt_tail = (uint8_t)((g_evt_tail + 1U) % NEC_EVENT_FIFO_SIZE);
    return 1U;
}

void NEC_IR_GetStats(nec_stats_t *st)
{
    st->samples      = g_isr_samples;
    st->fifo_overflow = g_isr_overflow;
    st->glitch       = g_glitch_cnt;
    st->frame_ok     = g_frame_ok_cnt;
    st->repeat_ok    = g_repeat_ok_cnt;
    st->checksum_err = g_checksum_err_cnt;
    st->timing_err   = g_timing_err_cnt;
    st->evt_drop     = g_evt_drop;
}