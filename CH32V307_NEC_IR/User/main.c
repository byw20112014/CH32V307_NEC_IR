/********************************** (C) COPYRIGHT *******************************
* File Name          : main.c
* Description        : CH32V307 + VS1838B 红外遥控 NEC 解码演示
*
* 硬件连接：
*   VS1838B  VCC -> 3.3V      GND -> GND      OUT -> PA0（TIM2_CH1 输入捕获）
*   USART1   PA9(TX) -> USB 转串口模块 RXD；PA10(RX) -> TXD；GND 共地；115200-8-N-1
*   LED      PC0 -> 音量状态灯（收到有效帧时闪 20 ms 再回到音量状态）
*            PC1 -> 长按指示灯（收到重复码点亮，150 ms 无帧判定松开后熄灭）
*
* 演示行为（方案 A）：
*   - 收到任意一帧校验通过的 NEC 帧：PC0 先反相“事件前正在显示的电平”保持 20 ms（闪一下），
*     随后回到最新的音量状态。所以：
*       · 灭着按音量+：反相亮 20 ms 后音量 ON，表现为直接点亮并保持；
*       · 亮着按音量-：反相灭 20 ms 后音量 OFF，表现为直接熄灭；
*       · 音量状态不变的键（电源键、未映射键、重复按同一个音量键）：能看到 20 ms 的反相闪烁；
*   - 音量+ 键：音量状态置 ON，PC0 常亮（后续帧到达仍会闪 20 ms 提示接收成功）；
*   - 音量- 键：音量状态置 OFF，PC0 常灭（收到帧时短暂亮 20 ms 作为接收提示）；
*   - 电源键  ：串口额外打印 [POWER] addr / cmd；
*   - 按住不放：遥控器每约 108 ms 发一次重复码（9 ms 低 + 2.25 ms 高），
*     第一次重复码到达时 PC1 亮并打印 [HOLD]，重复码期间不覆盖键值；
*   - 松开或 150 ms 内没有任何有效帧/重复码：PC1 灭并打印 [RELEASE]；
*   - 反码校验失败：打印 [INVALID]，整帧丢弃，不闪灯、不更新键值、不续活长按。
*
* 键值映射：
*   下面的 KEY_VOL_PLUS / KEY_VOL_MINUS / KEY_POWER 是常见 NEC 遥控器的默认键值（占位）。
*   不同遥控器键值不一样：先看串口打印的 [FRAME] addr=0x.. cmd=0x..，把实际 cmd 填到这里即可。
*
* 可调参数集中在下方“用户配置”区，应用层状态全部在主循环，不使用任何阻塞延时。
*******************************************************************************/
#include "debug.h"
#include "nec_ir.h"
#include "tick.h"
#include "led.h"
#include <stdio.h>

/* ============================ 用户配置 ============================ */
#define UART_BAUDRATE                  115200U

#define NEC_PC0_FLASH_MS               20U     /* 有效帧到达时 PC0 取反闪烁时间 */
#define NEC_KEY_RELEASE_TIMEOUT_MS     150U    /* 超过该时间没有任何帧/重复码 -> 判定松开 */

/* 键值映射（只比较 cmd 字节；按实际遥控器串口打印值修改） */
#define KEY_VOL_PLUS                   0x46U   /* 音量+ -> PC0 音量状态 ON  */
#define KEY_VOL_MINUS                  0x15U   /* 音量- -> PC0 音量状态 OFF */
#define KEY_POWER                      0x45U   /* 电源键 -> 打印地址和键值   */

/* ============================ 应用状态（仅主循环访问） ============================ */
static uint8_t  g_volume_on = 0U;               /* PC0 音量状态：0=灭，1=亮 */
static uint8_t  g_flash_active = 0U;            /* 1=正在 20 ms 接收闪烁中 */
static uint8_t  g_flash_level = 0U;             /* 闪烁期间 PC0 要输出 20 ms 的电平（事件前显示电平的反相） */
static uint8_t  g_pc0_level = 0U;               /* PC0 当前实际输出的逻辑电平（0=灭，1=亮） */
static uint32_t g_flash_start_ms = 0U;

static uint8_t  g_key_alive = 0U;               /* 1=按键仍被按住（正常帧或重复码在续活） */
static uint8_t  g_long_press = 0U;              /* 1=已收到重复码，进入长按 */
static uint8_t  g_have_last_key = 0U;           /* 1=有可沿用的上次有效键值 */
static uint8_t  g_last_cmd = 0U;
static uint32_t g_last_rx_ms = 0U;              /* 最近一次有效帧/重复码的到达时刻 */

/* ============================ 函数声明 ============================ */
static void UART1_Init(uint32_t baudrate);
static void LED_Update(uint32_t now);
static void App_HandleEvent(const nec_event_t *ev, uint32_t now);
static void App_CheckTimeout(uint32_t now);
static void App_PrintBanner(void);

/* ============================ USART1：PA9 TX / PA10 RX，115200-8-N-1 ============================ */
static void UART1_Init(uint32_t baudrate)
{
    GPIO_InitTypeDef  gpio = {0};
    USART_InitTypeDef usart = {0};

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_USART1 | RCC_APB2Periph_GPIOA, ENABLE);

    gpio.GPIO_Pin   = GPIO_Pin_9;               /* TX：复用推挽 */
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    gpio.GPIO_Mode  = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOA, &gpio);

    gpio.GPIO_Pin  = GPIO_Pin_10;               /* RX：上拉输入（本演示只用发送） */
    gpio.GPIO_Mode = GPIO_Mode_IPU;
    GPIO_Init(GPIOA, &gpio);

    usart.USART_BaudRate            = baudrate;
    usart.USART_WordLength          = USART_WordLength_8b;
    usart.USART_StopBits            = USART_StopBits_1;
    usart.USART_Parity              = USART_Parity_No;
    usart.USART_HardwareFlowControl = USART_HardwareFlowControl_None;
    usart.USART_Mode                = USART_Mode_Tx;
    USART_Init(USART1, &usart);
    USART_Cmd(USART1, ENABLE);
    /* printf 的重定向在 Debug/debug.c 的 _write() 中，阻塞轮询 USART1 TC 发送 */
}

/* ============================ LED 统一刷新 ============================
 * 调用时机：事件处理后、超时检查后、主循环每圈。
 *   PC0 = 闪烁窗口内 ? g_flash_level : g_volume_on
 *         其中 g_flash_level 是“收到有效帧之前 PC0 正在显示电平的反相”，
 *         所以每次有效帧都会先反相 20 ms 闪一下，再回到最新的音量状态：
 *           - 灭着按音量+   → 反相(亮)与音量 ON 重合，表现为立即点亮；
 *           - 亮着按音量-   → 反相(灭)与音量 OFF 重合，表现为立即熄灭；
 *           - 亮着按音量+/电源/未映射键 → 先灭 20 ms 再亮，看得见闪；
 *           - 灭着按音量-/电源/未映射键 → 先亮 20 ms 再灭，看得见闪。
 *   PC1 = 按键存活且已进入长按
 * ==================================================================== */
static void LED_Update(uint32_t now)
{
    uint8_t pc0;

    if ((g_flash_active != 0U) && ((uint32_t)(now - g_flash_start_ms) >= NEC_PC0_FLASH_MS))
    {
        g_flash_active = 0U;
    }

    if (g_flash_active != 0U)
    {
        pc0 = g_flash_level;
    }
    else
    {
        pc0 = g_volume_on;
    }
    g_pc0_level = pc0;

    LED_Set(LED_PC0, pc0);
    LED_Set(LED_PC1, ((g_key_alive != 0U) && (g_long_press != 0U)) ? 1U : 0U);
}

/* ============================ 处理一条解码事件 ============================ */
static void App_HandleEvent(const nec_event_t *ev, uint32_t now)
{
    switch (ev->type)
    {
        case NEC_EVT_FRAME:
            /* 有效帧：续活按键、开始 20 ms 闪烁、先刷 LED 再打印（避免串口耗时吃掉闪灯时间） */
            g_last_rx_ms    = now;
            g_key_alive     = 1U;
            g_long_press    = 0U;               /* 新的一次按键，长按从后续重复码开始算 */
            g_have_last_key = 1U;
            g_last_cmd      = ev->cmd;
            g_flash_active  = 1U;
            g_flash_start_ms = now;
            g_flash_level   = (g_pc0_level != 0U) ? (uint8_t)0U : (uint8_t)1U;  /* 反相“事件前正在显示的电平” */

            if (ev->cmd == KEY_VOL_PLUS)
            {
                g_volume_on = 1U;
            }
            else if (ev->cmd == KEY_VOL_MINUS)
            {
                g_volume_on = 0U;
            }
            else
            {
                /* 电源键或其他未映射键：不改变音量状态 */
            }

            LED_Update(now);

            printf("[FRAME] addr=0x%02X cmd=0x%02X\r\n", (unsigned)ev->addr, (unsigned)ev->cmd);
            if (ev->cmd == KEY_VOL_PLUS)
            {
                printf("[KEY] VOL+ -> PC0 volume state ON\r\n");
            }
            else if (ev->cmd == KEY_VOL_MINUS)
            {
                printf("[KEY] VOL- -> PC0 volume state OFF\r\n");
            }
            else if (ev->cmd == KEY_POWER)
            {
                printf("[POWER] addr=0x%02X cmd=0x%02X\r\n", (unsigned)ev->addr, (unsigned)ev->cmd);
            }
            else
            {
                printf("[KEY] unmapped cmd=0x%02X -> fill it into KEY_xxx in main.c\r\n", (unsigned)ev->cmd);
            }
            break;

        case NEC_EVT_REPEAT:
            /* 重复码：只续活按键，不覆盖 g_last_cmd / 不触发 20 ms 闪烁 / 不改音量状态 */
            g_last_rx_ms = now;
            if (g_have_last_key == 0U)
            {
                break;                          /* 还没收到过有效帧，孤立重复码直接忽略 */
            }
            g_key_alive = 1U;
            if (g_long_press == 0U)
            {
                g_long_press = 1U;              /* 长按从此开始：PC1 亮（只打印一次，避免刷屏） */
                LED_Update(now);
                printf("[HOLD] long press cmd=0x%02X (PC1 ON)\r\n", (unsigned)g_last_cmd);
            }
            break;

        case NEC_EVT_INVALID:
            /* 反码校验失败：只提示，不续活、不闪灯、不更新键值 */
            printf("[INVALID] addr=0x%02X cmd=0x%02X checksum mismatch, frame dropped\r\n",
                   (unsigned)ev->addr, (unsigned)ev->cmd);
            break;

        default:
            break;
    }
}

/* ============================ 150 ms 无帧 -> 判定松开 ============================ */
static void App_CheckTimeout(uint32_t now)
{
    if ((g_key_alive != 0U) && ((uint32_t)(now - g_last_rx_ms) > NEC_KEY_RELEASE_TIMEOUT_MS))
    {
        g_key_alive     = 0U;
        g_have_last_key = 0U;                   /* 释放后不再沿用旧键值，孤立的重复码会被忽略 */

        if (g_long_press != 0U)
        {
            g_long_press = 0U;
            LED_Update(now);                    /* 立刻熄灭 PC1，不等下一圈 */
            printf("[RELEASE] no frame for %u ms -> key released (PC1 OFF)\r\n",
                   (unsigned)NEC_KEY_RELEASE_TIMEOUT_MS);
        }
    }
}

static void App_PrintBanner(void)
{
    printf("\r\n==============================================\r\n");
    printf(" CH32V307 NEC IR decoder (VS1838B + TIM2 capture)\r\n");
    printf(" SYSCLK: %u Hz\r\n", (unsigned)SystemCoreClock);
    printf(" IR    : PA0 -> TIM2_CH1, both edges, 1 us/count (16-bit, wrap 65536 us)\r\n");
    printf(" UART1 : PA9(TX)/PA10(RX), %u-8-N-1\r\n", (unsigned)UART_BAUDRATE);
    printf(" LED   : PC0 = volume state + %u ms flash on valid frame\r\n", (unsigned)NEC_PC0_FLASH_MS);
    printf("         PC1 = long press (repeat code), release after %u ms idle\r\n",
           (unsigned)NEC_KEY_RELEASE_TIMEOUT_MS);
    printf(" MAP   : VOL+ = 0x%02X, VOL- = 0x%02X, POWER = 0x%02X (edit in main.c)\r\n",
           (unsigned)KEY_VOL_PLUS, (unsigned)KEY_VOL_MINUS, (unsigned)KEY_POWER);
    printf("==============================================\r\n");
}

/* ============================ main ============================ */
int main(void)
{
    nec_event_t ev;
    uint32_t    now;

    NVIC_PriorityGroupConfig(NVIC_PriorityGroup_2);
    SystemCoreClockUpdate();
    Delay_Init();

    UART1_Init(UART_BAUDRATE);      /* 先开串口，启动信息可完整打印 */
    LED_Init();                     /* PC0 / PC1 推挽输出，默认熄灭 */
    Tick_Init();                    /* TIM3 1 ms 节拍，供 20 ms / 150 ms 计时 */
    NEC_IR_Init();                  /* PA0 / TIM2_CH1 双边沿捕获 */

    App_PrintBanner();

    while (1)
    {
        NEC_IR_Poll();                                  /* 主循环消费采样 FIFO、跑 NEC 状态机 */
        while (NEC_IR_GetEvent(&ev) != 0U)
        {
            App_HandleEvent(&ev, Tick_GetMs());         /* 打印 / 键值映射 / 闪烁 / 长按事件 */
        }

        now = Tick_GetMs();
        App_CheckTimeout(now);                          /* 150 ms 无帧 -> 按键释放 */
        LED_Update(now);                                /* 刷新 PC0 闪烁窗口与 PC1 长按灯 */
    }
}