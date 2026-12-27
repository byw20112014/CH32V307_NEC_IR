/********************************** (C) COPYRIGHT *******************************
* File Name          : led.h
* Description        : 板载 LED：PC0（音量状态 + 有效帧闪 20 ms）、PC1（长按指示）
*
* 默认按“高电平点亮”写（LED_ACTIVE_HIGH = 1）。如果开发板是低电平点亮，
* 只把 LED_ACTIVE_HIGH 改成 0 即可，应用层逻辑不用动。
*******************************************************************************/
#ifndef __LED_H
#define __LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "ch32v30x.h"

#define LED_ACTIVE_HIGH     1U          /* 1: 高电平点亮；0: 低电平点亮 */

typedef enum
{
    LED_PC0 = 0,                        /* PC0：音量+ 亮 / 音量- 灭；收到有效帧闪 20 ms */
    LED_PC1 = 1                         /* PC1：长按亮，150 ms 无帧释放后灭 */
} led_id_t;

void LED_Init(void);                    /* PC0、PC1 推挽输出，初始熄灭 */
void LED_Set(led_id_t id, uint8_t on);  /* on=1 点亮，on=0 熄灭（自动按 LED_ACTIVE_HIGH 取反） */

#ifdef __cplusplus
}
#endif

#endif /* __LED_H */