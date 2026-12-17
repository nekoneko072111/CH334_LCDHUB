#include "hub_vibration.h"
#include "hub_guard.h"
#include "ch32v30x.h"

/* U22 is a contact, not an accelerometer. Look for separated peaks in
 * contact activity, not a high sustained edge rate. */
#define SLOT_MS          25u
#define PEAK_EDGES       8u
#define VALLEY_EDGES     2u
#define MAX_WIDTH_SLOTS  (125u / SLOT_MS)
#define MIN_GAP_SLOTS    (100u / SLOT_MS)
#define MAX_GAP_SLOTS    (300u / SLOT_MS)
#define SHAKE_PEAKS      4u
#define QUIET_MS         800u
#define COLOR_MS         1000u

static volatile uint32_t vibration_edges;

/* WCH-Link: nonempty slots only, so idle time does not erase a gesture. */
#define HISTORY_SIZE 1024u
static volatile struct { uint16_t slot, edges; } vibration_history[HISTORY_SIZE];
static volatile uint16_t vibration_write, vibration_last_trigger;
static volatile uint32_t vibration_triggers;

void EXTI15_10_IRQHandler(void) __attribute__((interrupt("WCH-Interrupt-fast")));
void EXTI15_10_IRQHandler(void)
{
    if (EXTI->INTFR & EXTI_Line11) {
        EXTI->INTFR = EXTI_Line11;
        ++vibration_edges;
    }
}

void HubVibration_Init(void)
{
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_AFIO, ENABLE);
    /* PA11 already has a 100k pulldown on the PCB. */
    GPIO_InitTypeDef pin = { .GPIO_Pin = GPIO_Pin_11, .GPIO_Mode = GPIO_Mode_IN_FLOATING };
    GPIO_Init(GPIOA, &pin);
    GPIO_EXTILineConfig(GPIO_PortSourceGPIOA, GPIO_PinSource11);
    EXTI_InitTypeDef exti = {
        .EXTI_Line = EXTI_Line11, .EXTI_Mode = EXTI_Mode_Interrupt,
        .EXTI_Trigger = EXTI_Trigger_Rising_Falling, .EXTI_LineCmd = ENABLE
    };
    EXTI_Init(&exti);
    EXTI_ClearITPendingBit(EXTI_Line11);
    NVIC_EnableIRQ(EXTI15_10_IRQn);
}

VibrationPhase HubVibration_Poll(uint16_t now, uint8_t allowed)
{
    static uint32_t seen;
    static uint16_t since, sampled, slot;
    static uint8_t in_peak, gap, peaks;
    static enum { QUIET, ARMED, PLAYING } state;
    uint16_t dt = now - sampled;
    uint32_t edges = 0;
    if (dt >= HUB_TICKS(SLOT_MS)) {
        sampled = dt < HUB_TICKS(2u * SLOT_MS) ? sampled + HUB_TICKS(SLOT_MS) : now;
        ++slot;
        uint32_t total = vibration_edges;
        edges = total - seen;
        seen = total;
        if (edges) {
            vibration_history[vibration_write].slot = slot;
            vibration_history[vibration_write].edges = edges > UINT16_MAX ? UINT16_MAX : edges;
            vibration_write = (vibration_write + 1u) % HISTORY_SIZE;
        }
    }

    if (!allowed) {
        state = QUIET;
        since = now;
        return VIBRATION_IDLE;
    }
    uint16_t elapsed = now - since;
    if (state == PLAYING) {
        if (elapsed < HUB_TICKS(COLOR_MS)) return VIBRATION_RED;
        if (elapsed < HUB_TICKS(2u * COLOR_MS)) return VIBRATION_GREEN;
        if (elapsed < HUB_TICKS(3u * COLOR_MS)) return VIBRATION_BLUE;
        state = QUIET;
        since = now;
        return VIBRATION_IDLE;
    }
    if (dt < HUB_TICKS(SLOT_MS)) return VIBRATION_IDLE;
    if (state == QUIET) {
        if (edges > VALLEY_EDGES) since = now;
        else if (elapsed >= HUB_TICKS(QUIET_MS)) {
            in_peak = gap = peaks = 0;
            state = ARMED;
        }
        return VIBRATION_IDLE;
    }

    /* Measure start-to-start spacing. Saturate past the longest valid
     * interval so an old partial gesture cannot reappear after wrap. */
    if (gap <= MAX_GAP_SLOTS) ++gap;
    if (!in_peak) {
        if (edges >= PEAK_EDGES) {
            if (gap < MIN_GAP_SLOTS || gap > MAX_GAP_SLOTS) peaks = 0;
            gap = 0;
            in_peak = 1;
        }
        return VIBRATION_IDLE;
    }

    /* Require a real drop, even on the fourth peak. Continuous buzzing
     * cannot be counted as a series of shakes by a fixed dead time. */
    if (edges > VALLEY_EDGES) return VIBRATION_IDLE;
    in_peak = 0;
    if (gap > MAX_WIDTH_SLOTS) {
        peaks = 0;
        return VIBRATION_IDLE;
    }
    if (++peaks < SHAKE_PEAKS) return VIBRATION_IDLE;
    ++vibration_triggers;
    vibration_last_trigger = slot;
    since = now;
    state = PLAYING;
    return VIBRATION_RED;
}
