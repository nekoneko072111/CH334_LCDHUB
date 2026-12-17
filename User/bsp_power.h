#ifndef __BSP_POWER_H
#define __BSP_POWER_H

#include <stdint.h>

/* 5 路开关 */
enum {
    PWR_P1 = 0,   /* 端口1  PA8  TIM1_CH1 */
    PWR_P2,       /* 端口2  PA9  TIM1_CH2 */
    PWR_P3,       /* 端口3  PA10 TIM1_CH3 */
    PWR_A,        /* P-MOS A 适配器  PC6  TIM8_CH1 */
    PWR_B,        /* P-MOS B 电脑    PB9  TIM4_CH4 */
    PWR_NUM
};

void BSP_Power_Init(void);
void BSP_Power_SetDuty(uint8_t ch, uint16_t permille);   /* 0~1000 */
void BSP_Power_Off(uint8_t ch);
void BSP_Power_AllOff(void);

#endif
