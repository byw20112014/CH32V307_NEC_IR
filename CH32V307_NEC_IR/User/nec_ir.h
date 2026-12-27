/********************************** (C) COPYRIGHT *******************************
* File Name          : nec_ir.h
* Description        : VS1838B 一体式红外接收头 NEC 解码（CH32V307 / TIM2_CH1）
*
* 接线：
*   VS1838B VCC -> 3.3V（模块若标 5V 也可接 5V，OUT 为开集/推挽经上拉，3.3V 系统直接可用）
*   VS1838B GND -> GND
*   VS1838B OUT -> PA0（TIM2_CH1 输入捕获）
*
* 设计约定（与方案讨论一致）：
*   1) TIM2 1 MHz 计数（96 MHz / 96），1 计数 = 1 us；
*   2) 捕获中断里只做四件事：读 CCR1、求与上次边沿的差 dt、读当前电平、把样本压入 FIFO；
*   3) 所有时序判断、校验、状态机全部在主循环的 NEC_IR_Poll() 里跑；
*   4) 所有脉宽都用“区间阈值”判断，不做相等比较；短于 300 us 的毛刺直接丢弃；
*   5) 正常帧 32 位：地址、反地址、命令、反命令，两对反码都校验通过才算有效帧；
*   6) 重复码：9 ms 低 + 2.25 ms 高（无 32 位数据），只产生 REPEAT 事件，不覆盖上次键值。
*
* 注意（CH32V307 数据手册表 2-2）：TIM2~TIM5 是 16 位通用定时器。
*   1 MHz 计数时 16 位计数器 65.536 ms 回绕一次；NEC 相邻边沿最大间隔是引导码 9 ms，
*   远小于 65.536 ms，因此用 uint16_t 的模 2^16 差值 (uint16_t)(now - last) 即为真实 dt，
*   不需要额外的溢出计数。只有“相邻边沿间隔超过 65.536 ms”才会算错，而那种情况一定是空闲噪声。
*******************************************************************************/
#ifndef __NEC_IR_H
#define __NEC_IR_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "ch32v30x.h"

/* ============================ 硬件映射 ============================ */
#define NEC_GPIO_CLK            RCC_APB2Periph_GPIOA
#define NEC_GPIO_PORT           GPIOA
#define NEC_GPIO_PIN            GPIO_Pin_0              /* PA0 -> TIM2_CH1（默认映射，无需重映射） */
#define NEC_TIM                 TIM2
#define NEC_TIM_CLK             RCC_APB1Periph_TIM2
#define NEC_TIM_IRQN            TIM2_IRQn
#define NEC_TIM_PSC             (96U - 1U)              /* 96 MHz / 96 = 1 MHz -> 1 us/count */

/* ============================ 采样 FIFO ============================ */
#define NEC_SAMPLE_FIFO_SIZE    32U                     /* 必须是 2 的幂 */
#define NEC_SAMPLE_FIFO_MASK    (NEC_SAMPLE_FIFO_SIZE - 1U)

typedef struct
{
    uint32_t dt_us;     /* 本次边沿距上次边沿的时间（us），即“上一个电平段”的持续时间 */
    uint8_t  level;     /* 本次边沿之后的引脚电平：1=高电平，0=低电平 */
} nec_sample_t;

/* ============================ 时序阈值（us） ============================
 * NEC 标准（VS1838B 输出反相：有载波=低，空闲=高）：
 *   正常引导：9000 低 + 4500 高
 *   重复引导：9000 低 + 2250 高（随后 560 低 + 空闲高）
 *   数据位  ：固定 560 低 + 高 560（0）或 1690（1）
 * 遥控器晶振偏差、接收头脉宽失真、温度漂移都会让实测值偏离标称值，
 * 所以下面全部是“区间”而不是等号。
 * ========================================================================= */
#define NEC_T_GLITCH_US         300U                    /* 短于该值的脉冲视为毛刺丢弃 */
#define NEC_T_LEADER_LOW_MIN    7500U                   /* 引导低电平 9000 us 窗口（±1.5 ms，容忍约 ±16% 偏差） */
#define NEC_T_LEADER_LOW_MAX    10500U
#define NEC_T_LEADER_HIGH_MIN   3800U                   /* 正常帧引导高电平 4500 us 窗口 */
#define NEC_T_LEADER_HIGH_MAX   5200U
#define NEC_T_REPEAT_HIGH_MIN   1900U                   /* 重复码引导高电平 2250 us 窗口 */
#define NEC_T_REPEAT_HIGH_MAX   2600U
#define NEC_T_BIT_LOW_MIN       350U                    /* 每一位固定的低电平 560 us 窗口 */
#define NEC_T_BIT_LOW_MAX       800U
#define NEC_T_BIT0_HIGH_MIN     350U                    /* bit0 的高电平 560 us 窗口 */
#define NEC_T_BIT0_HIGH_MAX     800U
#define NEC_T_BIT1_HIGH_MIN     1300U                   /* bit1 的高电平 1690 us 窗口 */
#define NEC_T_BIT1_HIGH_MAX     2000U

/* 调试开关：1 = 主循环把每个边沿样本的 dt/level 打到串口（上板初期抓时序用），0 = 关闭 */
#ifndef NEC_RAW_TRACE
#define NEC_RAW_TRACE           0
#endif

/* ============================ 解码事件 ============================ */
typedef enum
{
    NEC_EVT_NONE = 0,
    NEC_EVT_FRAME,      /* 收满 32 位且两组反码校验通过 */
    NEC_EVT_REPEAT,     /* 重复码：沿用上一次有效帧的 addr/cmd，不覆盖 */
    NEC_EVT_INVALID     /* 收满 32 位但反码校验失败（丢帧，不更新键值） */
} nec_event_type_t;

typedef struct
{
    nec_event_type_t type;
    uint8_t          addr;
    uint8_t          cmd;
} nec_event_t;

/* ============================ 运行统计 ============================ */
typedef struct
{
    uint32_t samples;       /* 捕获中断入队的边沿样本总数 */
    uint32_t fifo_overflow; /* FIFO 满导致丢弃的样本数 */
    uint32_t glitch;        /* 被毛刺过滤掉的样本数 */
    uint32_t frame_ok;      /* 校验通过的有效帧数 */
    uint32_t repeat_ok;     /* 有效重复码数 */
    uint32_t checksum_err;  /* 反码校验失败帧数 */
    uint32_t timing_err;    /* 引导码/数据位时序落不进窗口的次数 */
    uint32_t evt_drop;      /* 事件 FIFO 满丢弃数 */
} nec_stats_t;

/* ============================ 接口 ============================ */
void    NEC_IR_Init(void);                      /* GPIO + TIM2 双边沿捕获 + NVIC */
void    NEC_IR_CaptureISR(void);                /* 由 TIM2_IRQHandler 调用：只算 dt、读电平、入 FIFO */
void    NEC_IR_Poll(void);                      /* 主循环调用：取出 FIFO 样本送入状态机 */
uint8_t NEC_IR_GetEvent(nec_event_t *ev);       /* 主循环取一个解码事件，1=取到，0=没有 */
void    NEC_IR_GetStats(nec_stats_t *st);       /* 读取统计信息 */

#ifdef __cplusplus
}
#endif

#endif /* __NEC_IR_H */