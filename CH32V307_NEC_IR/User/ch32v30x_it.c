/********************************** (C) COPYRIGHT *******************************
* File Name          : ch32v30x_it.c
* Description        : 中断服务函数入口
*
* 本工程用到的中断：
*   TIM2_IRQHandler : PA0 输入捕获（双边沿） -> NEC_IR_CaptureISR()  仅算 dt + 入 FIFO
*   TIM3_IRQHandler : 1 ms 系统节拍          -> Tick_IRQHandler()     仅 g_tick_ms++
*******************************************************************************/
#include "ch32v30x_it.h"
#include "nec_ir.h"
#include "tick.h"

void NMI_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void HardFault_Handler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM2_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void TIM3_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));

void NMI_Handler(void)
{
    while (1)
    {
    }
}

void HardFault_Handler(void)
{
    NVIC_SystemReset();
    while (1)
    {
    }
}

/* TIM2 捕获中断：只把 {dt, level} 塞进采样 FIFO，其余全部交给主循环 */
void TIM2_IRQHandler(void)
{
    NEC_IR_CaptureISR();
}

/* TIM3 更新中断：1 ms 节拍 */
void TIM3_IRQHandler(void)
{
    Tick_IRQHandler();
}