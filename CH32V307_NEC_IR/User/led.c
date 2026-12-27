/********************************** (C) COPYRIGHT *******************************
* File Name          : led.c
* Description        : PC0 / PC1 LED 驱动
*******************************************************************************/
#include "led.h"

#define LED_GPIO_CLK        RCC_APB2Periph_GPIOC
#define LED_GPIO_PORT       GPIOC
#define LED_PC0_PIN         GPIO_Pin_0
#define LED_PC1_PIN         GPIO_Pin_1

void LED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    RCC_APB2PeriphClockCmd(LED_GPIO_CLK, ENABLE);

    gpio.GPIO_Pin   = LED_PC0_PIN | LED_PC1_PIN;
    gpio.GPIO_Mode  = GPIO_Mode_Out_PP;
    gpio.GPIO_Speed = GPIO_Speed_50MHz;
    GPIO_Init(LED_GPIO_PORT, &gpio);

    LED_Set(LED_PC0, 0U);
    LED_Set(LED_PC1, 0U);
}

void LED_Set(led_id_t id, uint8_t on)
{
    uint16_t pin = (id == LED_PC1) ? LED_PC1_PIN : LED_PC0_PIN;
    uint8_t  high;

#if (LED_ACTIVE_HIGH != 0)
    high = (on != 0U) ? 1U : 0U;
#else
    high = (on != 0U) ? 0U : 1U;
#endif

    GPIO_WriteBit(LED_GPIO_PORT, pin, (high != 0U) ? Bit_SET : Bit_RESET);
}