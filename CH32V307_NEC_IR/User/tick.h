/********************************** (C) COPYRIGHT *******************************
* File Name          : tick.h
* Description        : TIM3 1 ms 系统节拍（只给主循环做 20 ms 闪烁 / 150 ms 释放计时）
*******************************************************************************/
#ifndef __TICK_H
#define __TICK_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "ch32v30x.h"

void     Tick_Init(void);           /* TIM3: 96 MHz / 96 / 1000 = 1 kHz -> 1 ms 中断 */
uint32_t Tick_GetMs(void);          /* 读取上电以来的毫秒数（32 位，约 49.7 天回绕，无符号差值安全） */
void     Tick_IRQHandler(void);     /* 由 TIM3_IRQHandler 调用 */

#ifdef __cplusplus
}
#endif

#endif /* __TICK_H */