/********************************** (C) COPYRIGHT *******************************
* File Name          : tick.c
* Description        : TIM3 1 ms 系统节拍实现
*
* TIM3 与 TIM2 同在 APB1，定时器时钟 96 MHz。
*   PSC = 95  -> 1 MHz（1 us/count）
*   ARR = 999 -> 1 kHz 更新中断，即每 1 ms 一次
* 中断只做一件事：g_tick_ms++。主循环用 Tick_GetMs() 的无符号差值算 20 ms / 150 ms。
*******************************************************************************/
#include "tick.h"

static volatile uint32_t g_tick_ms = 0U;

void Tick_Init(void)
{
    TIM_TimeBaseInitTypeDef tb = {0};
    NVIC_InitTypeDef        nvic = {0};

    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM3, ENABLE);

    tb.TIM_Prescaler         = 96U - 1U;        /* 96 MHz / 96 = 1 MHz */
    tb.TIM_CounterMode       = TIM_CounterMode_Up;
    tb.TIM_Period            = 1000U - 1U;      /* 1 MHz / 1000 = 1 kHz -> 1 ms */
    tb.TIM_ClockDivision     = TIM_CKD_DIV1;
    tb.TIM_RepetitionCounter = 0U;
    TIM_TimeBaseInit(TIM3, &tb);

    TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
    TIM_ITConfig(TIM3, TIM_IT_Update, ENABLE);

    nvic.NVIC_IRQChannel                   = TIM3_IRQn;
    nvic.NVIC_IRQChannelPreemptionPriority = 2U;    /* 低于 TIM2 捕获（0），高于主循环 */
    nvic.NVIC_IRQChannelSubPriority        = 0U;
    nvic.NVIC_IRQChannelCmd                = ENABLE;
    NVIC_Init(&nvic);

    TIM_Cmd(TIM3, ENABLE);
}

uint32_t Tick_GetMs(void)
{
    return g_tick_ms;
}

void Tick_IRQHandler(void)
{
    if (TIM_GetITStatus(TIM3, TIM_IT_Update) != RESET)
    {
        TIM_ClearITPendingBit(TIM3, TIM_IT_Update);
        g_tick_ms++;
    }
}