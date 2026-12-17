#include "bsp_adc.h"
#include "ch32v30x_opa.h"
#include "debug.h"

static volatile uint16_t samples[2][ADC_SCANS][ADC_NUM];
static int16_t adc_offset;

static void adc_gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOB |
                           RCC_APB2Periph_GPIOC | RCC_APB2Periph_ADC1 |
                           RCC_APB2Periph_AFIO, ENABLE);
    RCC_ADCCLKConfig(RCC_PCLK2_Div8);            /* 96M/8 = 12MHz */

    g.GPIO_Mode = GPIO_Mode_AIN;
    g.GPIO_Speed = GPIO_Speed_50MHz;

    /* PA0~PA3：OPA 输出 / ADC 输入 */
    g.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_Init(GPIOA, &g);

    /* PB0/PB1/PB2 与 PB10~PB15：OPA 输入 / ADC 输入 */
    g.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2;
    GPIO_Init(GPIOB, &g);
    g.GPIO_Pin = GPIO_Pin_10 | GPIO_Pin_11 | GPIO_Pin_12 |
                 GPIO_Pin_13 | GPIO_Pin_14 | GPIO_Pin_15;
    GPIO_Init(GPIOB, &g);

    /* PC0~PC3 电压采样 */
    g.GPIO_Pin = GPIO_Pin_0 | GPIO_Pin_1 | GPIO_Pin_2 | GPIO_Pin_3;
    GPIO_Init(GPIOC, &g);
}

static void opa_init(void)
{
    OPA_InitTypeDef o;

    OPA_StructInit(&o);
    o.PSEL = CHP0;
    o.NSEL = CHN0;
    o.Mode = OUT_IO_OUT0;          /* OUT0 在 PA3/2/1/0，经外部 15k 反馈 */

    o.OPA_NUM = OPA1; OPA_Init(&o); OPA_Cmd(OPA1, ENABLE);
    o.OPA_NUM = OPA2; OPA_Init(&o); OPA_Cmd(OPA2, ENABLE);
    o.OPA_NUM = OPA3; OPA_Init(&o); OPA_Cmd(OPA3, ENABLE);
    o.OPA_NUM = OPA4; OPA_Init(&o); OPA_Cmd(OPA4, ENABLE);
}

static void adc_init(void)
{
    static const uint8_t channels[ADC_NUM] = {
        [IDX_PC_I] = ADC_Channel_0,  [IDX_P3_I] = ADC_Channel_1,
        [IDX_P2_I] = ADC_Channel_2,  [IDX_P1_I] = ADC_Channel_3,
        [IDX_P1_V] = ADC_Channel_8,  [IDX_PC_V] = ADC_Channel_10,
        [IDX_ADP_V] = ADC_Channel_11, [IDX_P3_V] = ADC_Channel_12,
        [IDX_P2_V] = ADC_Channel_13
    };
    ADC_InitTypeDef a = {0};
    ADC_DeInit(ADC1);
    a.ADC_Mode               = ADC_Mode_Independent;
    a.ADC_ScanConvMode       = ENABLE;
    a.ADC_ContinuousConvMode = ENABLE;
    a.ADC_ExternalTrigConv   = ADC_ExternalTrigConv_None;
    a.ADC_DataAlign          = ADC_DataAlign_Right;
    a.ADC_NbrOfChannel       = ADC_NUM;
    a.ADC_Pga                = ADC_Pga_1;
    a.ADC_OutputBuffer       = ADC_OutputBuffer_Disable;
    ADC_Init(ADC1, &a);

    for (unsigned i = 0; i < ADC_NUM; ++i)
        ADC_RegularChannelConfig(ADC1, channels[i], i + 1, ADC_SampleTime_71Cycles5);

    ADC_Cmd(ADC1, ENABLE);
    Delay_Us(10);
    /* 库函数会重复校准并读 RDATAR；此时不能启动 DMA。 */
    adc_offset = Get_CalibrationValue(ADC1);
}

static void dma_init(void)
{
    DMA_InitTypeDef d;

    RCC_AHBPeriphClockCmd(RCC_AHBPeriph_DMA1, ENABLE);

    DMA_DeInit(DMA1_Channel1);
    d.DMA_PeripheralBaseAddr = (uint32_t)&ADC1->RDATAR;
    d.DMA_MemoryBaseAddr     = (uint32_t)samples;
    d.DMA_DIR                = DMA_DIR_PeripheralSRC;
    d.DMA_BufferSize         = 2 * ADC_SCANS * ADC_NUM;
    d.DMA_PeripheralInc      = DMA_PeripheralInc_Disable;
    d.DMA_MemoryInc          = DMA_MemoryInc_Enable;
    d.DMA_PeripheralDataSize = DMA_PeripheralDataSize_HalfWord;
    d.DMA_MemoryDataSize     = DMA_MemoryDataSize_HalfWord;
    d.DMA_Mode               = DMA_Mode_Circular;
    d.DMA_Priority           = DMA_Priority_High;
    d.DMA_M2M                = DMA_M2M_Disable;
    DMA_Init(DMA1_Channel1, &d);
    DMA_Cmd(DMA1_Channel1, ENABLE);
}

/* Pull the inverting input weakly toward ground, never drive the node.
 * Keep each port in AIN during turn-on: its 100 nF voltage sense lags VBUS. */
static void bias_input(uint16_t pin, uint8_t on)
{
    GPIO_InitTypeDef g = {0};
    g.GPIO_Pin = pin;
    g.GPIO_Mode = on ? GPIO_Mode_IPD : GPIO_Mode_AIN;
    GPIO_Init(GPIOB, &g);
}

void BSP_ADC_PortBias(uint8_t ports)
{
    bias_input(GPIO_Pin_11, ports & 1u);
    bias_input(GPIO_Pin_10, ports & 2u);
    bias_input(GPIO_Pin_2,  ports & 4u);
}

void BSP_ADC_Init(uint8_t bias_up)
{
    adc_gpio_init();
    if (bias_up) bias_input(GPIO_Pin_1, 1);
    opa_init();
    adc_init();
    dma_init();
    ADC_DMACmd(ADC1, ENABLE);
    ADC_SoftwareStartConvCmd(ADC1, ENABLE);
}

int BSP_ADC_ReadBlock(AdcBlock *out)
{
    const uint32_t ready = DMA1_FLAG_HT1 | DMA1_FLAG_TC1;
    uint32_t flags = DMA1->INTFR;
    if (flags & DMA1_FLAG_TE1) return -1;
    if (!(flags & ready)) return 0;

    /* 只读 DMA 已填完的半区。软启动期间可能同时积压半满和全满标志。 */
    DMA1->INTFCR = ready;
    uint16_t remaining = DMA_GetCurrDataCounter(DMA1_Channel1);
    unsigned half = (remaining == 0 || remaining > ADC_SCANS * ADC_NUM) ? 1 : 0;
    for (unsigned i = 0; i < ADC_NUM; ++i) {
        int32_t sum = 0;
        for (unsigned n = 0; n < ADC_SCANS; ++n) {
            int32_t v = samples[half][n][i];
            if (v != 0 && v != 4095) v += adc_offset;
            sum += v < 0 ? 0 : (v > 4095 ? 4095 : v);
        }
        out->sum[i] = sum;
        int32_t step = 0;
        for (unsigned n = 0; n < 4; ++n)
            step += (int32_t)samples[half][ADC_SCANS - 4u + n][i] - samples[half][n][i];
        out->step[i] = step / 4;
    }
    /* 若求和时发生换区，丢弃本次结果，新标志留给下一次读取。 */
    flags = DMA1->INTFR;
    if (flags & DMA1_FLAG_TE1) return -1;
    return (flags & ready) ? 0 : 1;
}
