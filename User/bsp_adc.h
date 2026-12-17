#ifndef __BSP_ADC_H
#define __BSP_ADC_H

#include <stdint.h>

/* DMA 顺序与接线表一致，下标不是 ADC 通道号。 */
enum {
    IDX_PC_I,       /* IN0  PA0  OPA4 反向压差，仅诊断，不是上行总电流 */
    IDX_P3_I,       /* IN1  PA1  端口3 电流 (OPA3) */
    IDX_P2_I,       /* IN2  PA2  端口2 电流 (OPA2) */
    IDX_P1_I,       /* IN3  PA3  端口1 电流 (OPA1) */
    IDX_P1_V,       /* IN8  PB0  端口1 电压 */
    IDX_PC_V,       /* IN10 PC0  电脑  电压 */
    IDX_ADP_V,      /* IN11 PC1  适配器电压 */
    IDX_P3_V,       /* IN12 PC2  端口3 电压 */
    IDX_P2_V,       /* IN13 PC3  端口2 电压 */
    ADC_NUM
};

/* 12 MHz / (71.5 + 12.5) / 9，64 轮约 4.032 ms。保留求和精度。 */
#define ADC_SCANS 64u
#define ADC_RANK_US 7u
#define ADC_BLOCK_US (ADC_RANK_US * ADC_NUM * ADC_SCANS)
typedef struct {
    uint32_t sum[ADC_NUM];
    int16_t step[ADC_NUM]; /* 单块内末四轮与首四轮的均值差，单位为 ADC 码 */
} AdcBlock;

void BSP_ADC_Init(uint8_t bias_up);
void BSP_ADC_PortBias(uint8_t ports);
/* 1: 新的完整块；0: 等待下一块；-1: DMA 错误。 */
int BSP_ADC_ReadBlock(AdcBlock *out);

#endif
