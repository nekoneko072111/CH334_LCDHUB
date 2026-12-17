#include "bsp_power.h"
#include "ch32v30x.h"

#define PWM_ARR   4799u        /* 96MHz / (4799+1) = 20kHz */

static uint16_t duty_to_ccr(uint16_t permille)
{
    if (permille >= 1000) return PWM_ARR + 1;      /* 100% 常通 */
    return (uint16_t)(((uint32_t)permille * (PWM_ARR + 1)) / 1000u);
}

static void pwm_gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_AFIO |
                           RCC_APB2Periph_TIM1 | RCC_APB2Periph_TIM8, ENABLE);
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM4, ENABLE);

    g.GPIO_Mode  = GPIO_Mode_AF_PP;
    g.GPIO_Speed = GPIO_Speed_50MHz;

    g.GPIO_Pin = GPIO_Pin_8 | GPIO_Pin_9 | GPIO_Pin_10;   /* TIM1 CH1/2/3 */
    GPIO_Init(GPIOA, &g);

    g.GPIO_Pin = GPIO_Pin_6;                              /* TIM8 CH1 */
    GPIO_Init(GPIOC, &g);

    g.GPIO_Pin = GPIO_Pin_9;                              /* TIM4 CH4 */
    GPIO_Init(GPIOB, &g);
}

static void tim_base_init(TIM_TypeDef *TIMx)
{
    TIM_TimeBaseInitTypeDef t;

    t.TIM_Prescaler         = 0;
    t.TIM_CounterMode       = TIM_CounterMode_Up;
    t.TIM_Period            = PWM_ARR;
    t.TIM_ClockDivision     = TIM_CKD_DIV1;
    t.TIM_RepetitionCounter = 0;
    TIM_TimeBaseInit(TIMx, &t);
}

static void tim_oc_init(TIM_TypeDef *TIMx, uint8_t ch)
{
    TIM_OCInitTypeDef o;

    o.TIM_OCMode      = TIM_OCMode_PWM1;
    o.TIM_OutputState = TIM_OutputState_Enable;
    o.TIM_OutputNState = TIM_OutputNState_Disable;
    o.TIM_Pulse       = 0;
    o.TIM_OCPolarity  = TIM_OCPolarity_High;
    o.TIM_OCNPolarity = TIM_OCNPolarity_High;
    o.TIM_OCIdleState = TIM_OCIdleState_Reset;
    o.TIM_OCNIdleState = TIM_OCNIdleState_Reset;

    switch (ch) {
    case 1: TIM_OC1Init(TIMx, &o); TIM_OC1PreloadConfig(TIMx, TIM_OCPreload_Enable); break;
    case 2: TIM_OC2Init(TIMx, &o); TIM_OC2PreloadConfig(TIMx, TIM_OCPreload_Enable); break;
    case 3: TIM_OC3Init(TIMx, &o); TIM_OC3PreloadConfig(TIMx, TIM_OCPreload_Enable); break;
    case 4: TIM_OC4Init(TIMx, &o); TIM_OC4PreloadConfig(TIMx, TIM_OCPreload_Enable); break;
    }
}

void BSP_Power_Init(void)
{
    pwm_gpio_init();

    tim_base_init(TIM1);
    tim_oc_init(TIM1, 1);
    tim_oc_init(TIM1, 2);
    tim_oc_init(TIM1, 3);
    TIM_CtrlPWMOutputs(TIM1, ENABLE);
    TIM_Cmd(TIM1, ENABLE);

    tim_base_init(TIM8);
    tim_oc_init(TIM8, 1);
    TIM_CtrlPWMOutputs(TIM8, ENABLE);
    TIM_Cmd(TIM8, ENABLE);

    tim_base_init(TIM4);
    tim_oc_init(TIM4, 4);
    TIM_Cmd(TIM4, ENABLE);

    BSP_Power_AllOff();
}

void BSP_Power_SetDuty(uint8_t ch, uint16_t permille)
{
    uint16_t ccr = duty_to_ccr(permille);

    switch (ch) {
    case PWR_P1: TIM_SetCompare1(TIM1, ccr); break;
    case PWR_P2: TIM_SetCompare2(TIM1, ccr); break;
    case PWR_P3: TIM_SetCompare3(TIM1, ccr); break;
    case PWR_A:  TIM_SetCompare1(TIM8, ccr); break;
    case PWR_B:  TIM_SetCompare4(TIM4, ccr); break;
    }
}

void BSP_Power_Off(uint8_t ch)
{
    BSP_Power_SetDuty(ch, 0);
}

void BSP_Power_AllOff(void)
{
    uint8_t i;
    for (i = 0; i < PWR_NUM; i++) BSP_Power_Off(i);
}

