#include "debug.h"
#include "ch32v30x.h"
#include "bsp_power.h"
#include "bsp_lcd.h"

#if LCD_RGB_TEST

int main(void)
{
    static const uint16_t colors[] = { COLOR_RED, COLOR_GREEN, COLOR_BLUE };
    unsigned i = 0;

    SystemCoreClockUpdate();
    Delay_Init();
    BSP_Power_Init();  /* HUB 开关保持关闭，背光由常供 5V 供电 */
    LCD_Init();

    /* 初始化延时结束后，SysTick 改为 HCLK/8 向上计数，每秒自动重装。
       刷屏占用的时间计入这一秒，循环中不再调用会改写 SysTick 的 Delay_Ms。 */
    SysTick->CTLR = 0;
    SysTick->CNT = 0;
    SysTick->CMP = SystemCoreClock / 8u - 1u;
    SysTick->SR = 0;
    SysTick->CTLR = (1u << 3) | 1u;

    LCD_Fill(0, 0, LCD_W, LCD_H, colors[0]);
    LCD_Backlight(1);
    for (;;) {
        while ((SysTick->SR & 1u) == 0) {}
        SysTick->SR = 0;
        i = (i + 1u) % (sizeof(colors) / sizeof(colors[0]));
        LCD_Fill(0, 0, LCD_W, LCD_H, colors[i]);
    }
}

#else

#include "hub_display.h"
#include "hub_guard.h"
#include "hub_calibration.h"
#include "hub_store.h"
#include "hub_vibration.h"

#define DISPLAY_BLOCKS 32u
static HubGuard guard;
static HubCalibration calibration;
static HubAutoZero learning;

/* 供调试器读数：校正过的平均 ADC 码 x 64，顺序见 bsp_adc.h。 */
volatile AdcBlock hub_adc_mean;

/* 调试器可查看保护动作前的原始数据，关断后的零电压不能用于标定。 */
static volatile struct {
    uint16_t tick;
    uint8_t enabled, faults;
    AdcBlock block;
} history[128];

static void clock_init(void)
{
    TIM_TimeBaseInitTypeDef t = {0};
    RCC_APB1PeriphClockCmd(RCC_APB1Periph_TIM2, ENABLE);
    t.TIM_Prescaler = SystemCoreClock / 2000u - 1u;
    t.TIM_Period = 0xffff;
    t.TIM_CounterMode = TIM_CounterMode_Up;
    t.TIM_ClockDivision = TIM_CKD_DIV1;
    TIM_TimeBaseInit(TIM2, &t);
    TIM_Cmd(TIM2, ENABLE);
}

static void stop_with_alarm(HubAlarm alarm)
{
    HubGuard_Stop(&guard, alarm);
    HubDisplay_Update(NULL, SUPPLY_OFF, 0, alarm);
    for (;;) HubDisplay_DrawOne(VIBRATION_IDLE);
}

int main(void)
{
    SystemCoreClockUpdate();
    Delay_Init();
    BSP_Power_Init();
    LCD_Init();
    HubDisplay_Init();
    LCD_Backlight(1);
    uint8_t calibrated = HubStore_Load(&calibration);
    if (!calibrated) HubDisplay_Update(NULL, SUPPLY_OFF, 0, ALARM_NONE);
    uint8_t biased = 0;
    BSP_ADC_Init();
    HubVibration_Init();
    clock_init();

    unsigned count = 0, index = 0;
    AdcBlock acc = {0}, block;
    HubReading reading;
    uint16_t last = TIM_GetCounter(TIM2);

    for (;;) {
        int ready = BSP_ADC_ReadBlock(&block);
        uint16_t now = TIM_GetCounter(TIM2);
        if (ready < 0 || (uint16_t)(now - last) > HUB_TICKS(12))
            stop_with_alarm(ALARM_ADC);
        if (!ready) {
            uint8_t normal = calibrated && guard.enabled == HUB_ALL_PORTS && !guard.settling &&
                             !guard.faults && !guard.alarm;
            VibrationPhase phase = HubVibration_Poll(now, normal);
            if (guard.ramp) HubGuard_Ramp(&guard, now);
            else HubDisplay_DrawOne(phase);
            continue;
        }
        last = now;

        /* Keep the turn-on and release samples if commissioning fails.
         * A successful calibration starts a new normal startup trace. */
        if (index < 128u && (index || guard.enabled)) {
            history[index].tick = now;
            history[index].enabled = guard.enabled;
            history[index].faults = guard.faults;
            history[index].block = block;
            ++index;
        }

        if (!calibrated) {
            if (!guard.alarm && HubAutoZero_Sample(&learning, &calibration, &guard, &block, now)) {
                /* Gates are off and VBUS has discharged before programming.
                 * Resume through the normal power-source checks, not a bypass. */
                if (!HubStore_Save(&calibration) || !HubStore_Load(&calibration))
                    stop_with_alarm(ALARM_FLASH);
                calibrated = 1;
                index = 0;
                guard = (HubGuard){0};
                last = TIM_GetCounter(TIM2);
            }
            /* Keep sampling after a rejected calibration. A latched fault
             * must never start another power pulse or write a partial zero. */
            if (guard.alarm && count++ % DISPLAY_BLOCKS == 0) {
                HubMeasure(&calibration, &block, 0, 0, SUPPLY_OFF, &reading);
                HubDisplay_CalStopped(&reading, guard.faults, guard.alarm);
            }
            continue;
        }

        uint8_t previous = guard.enabled;
        HubSupply supply = guard.supply;
        HubAlarm alarm = guard.alarm;
        /* 保护始终用未做显示补偿的读数。 */
        HubMeasure(&calibration, &block, guard.enabled, biased, guard.supply, &reading);
        HubGuard_Sample(&guard, &reading, now);

        /* 电压分压器有滤波电容。软启动先按原量程保护，电压稳定后
           再切换该口，避免把充电时的电压滞后换算成数安培的假电流。 */
        uint8_t next = biased & guard.enabled;
        if (!guard.settling || (uint16_t)(now - guard.ramp_start) >= HUB_TICKS(10))
            next = guard.enabled;
        uint8_t changed = guard.enabled != previous || guard.supply != supply || guard.alarm != alarm;
        if (next != biased || changed) {
            if (next != biased) {
                BSP_ADC_PortBias(next);
                biased = next;
            }
            count = 0;
            acc = (AdcBlock){0};
            if (!changed) continue;
            HubMeasureDisplay(&calibration, &block, guard.enabled, biased, guard.supply, &reading);
            HubDisplay_Update(&reading, guard.supply, guard.faults, guard.alarm);
            continue;
        }

        /* 保护每个完整块都判断；显示另取 32 块均值，切换后不混入旧数据。 */
        for (unsigned i = 0; i < ADC_NUM; ++i) acc.sum[i] += block.sum[i];
        if (++count == DISPLAY_BLOCKS) {
            for (unsigned i = 0; i < ADC_NUM; ++i)
                acc.sum[i] = (acc.sum[i] + DISPLAY_BLOCKS / 2u) / DISPLAY_BLOCKS;
            hub_adc_mean = acc;
            HubMeasureDisplay(&calibration, &acc, guard.enabled, biased, guard.supply, &reading);
            HubDisplay_Update(&reading, guard.supply, guard.faults, guard.alarm);
            count = 0;
            acc = (AdcBlock){0};
        }
    }
}

#endif /* LCD_RGB_TEST */
