#include "hub_calibration.h"

#define WINDOW_BLOCKS 32u
#define DISCHARGED_MV 200u
#define MAX_IDLE_MA   25u

static const uint8_t vi[] = { IDX_P1_V, IDX_P2_V, IDX_P3_V };
static const uint8_t ii[] = { IDX_P1_I, IDX_P2_I, IDX_P3_I };

static uint32_t ratio(uint32_t current, uint32_t voltage)
{
    if (!voltage) return 0;
    return ((uint64_t)current * HUB_RATIO_SCALE + voltage / 2u) / voltage;
}

static uint8_t valid_ratio(uint32_t r)
{
    /* Reject a missing pull-down, a grounded ADC or a saturated amplifier. */
    return r >= 50000u && r <= 150000u;
}

uint8_t HubCalibrationValid(const HubCalibration *cal)
{
    if (!valid_ratio(cal->up_ratio) || cal->p2_reference < 80000u ||
        cal->p2_reference > 110000u) return 0;
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        const HubZero *p = &cal->port[i];
        if (!valid_ratio(p->ratio) || p->offset < -1000 || p->offset > 3000 ||
            p->slope_per_v > 4000u) return 0;
    }
    return 1;
}

/* Restart the whole window on drift, rather than averaging two operating
 * points. The total calibration time is bounded independently. */
static uint8_t collect(HubAutoZero *z, const AdcBlock *b)
{
    if (z->discard) {
        --z->discard;
        return 0;
    }
    for (unsigned j = 0; j < ADC_NUM && z->count; ++j) {
        uint32_t x = b->sum[j], y = z->first[j];
        uint32_t limit = j <= IDX_P1_I ? 400u : 600u;
        if ((x > y ? x - y : y - x) > limit) z->count = 0;
    }
    for (unsigned j = 0; j < ADC_NUM; ++j) {
        if (!z->count) z->sum[j] = z->first[j] = b->sum[j];
        else z->sum[j] += b->sum[j];
    }
    if (++z->count < WINDOW_BLOCKS) return 0;
    for (unsigned j = 0; j < ADC_NUM; ++j)
        z->sum[j] = (z->sum[j] + WINDOW_BLOCKS / 2u) / WINDOW_BLOCKS;
    z->count = 0;
    return 1;
}

static uint8_t fail(HubGuard *g, HubAlarm alarm)
{
    HubGuard_Stop(g, alarm);
    BSP_ADC_PortBias(0);
    return 0;
}

uint8_t HubAutoZero_Sample(HubAutoZero *z, HubCalibration *cal, HubGuard *g,
                           const AdcBlock *b, uint16_t now)
{
    HubReading r;
    if (g->alarm) return 0;
    /* Port currents are unknown until both ranges have been measured.
     * PA0 is upstream of all three outputs but excludes board consumption. */
    HubMeasure(cal, b, 0, 0, g->supply, &r);
    if (r.mv[HUB_UP] > 5500u || r.mv[HUB_ADP] > 5500u)
        return fail(g, ALARM_INPUT);
    if (r.mv[HUB_ADP] > 800u || r.mv[HUB_UP] < 4400u)
        return fail(g, ALARM_CAL_SOURCE);
    if (++z->elapsed > 1500u) return fail(g, ALARM_CAL_DATA);

    /* Once PA0 is calibrated, keep checking it through the final discharge.
     * Even the SUM must stay below the single-port budget during ramps. */
    if (r.bias_fault) return fail(g, ALARM_ADC);
    if (r.pc_ma >= HUB_PC_PORT_MA) return fail(g, ALARM_TOTAL);
    if (z->phase == CAL_OFF || z->phase == CAL_DRAIN) {
        for (unsigned i = 0; i < HUB_PORTS; ++i) {
            if (r.mv[i] > DISCHARGED_MV) {
                z->count = 0;
                if (z->elapsed > 1250u) return fail(g, ALARM_VBUS);
                return 0;
            }
        }
        if (z->phase == CAL_DRAIN) {
            if (r.reverse_code >= 4090u * ADC_SCANS) return fail(g, ALARM_ADC);
            return ++z->count >= 3u;
        }
        if (!collect(z, b)) return 0;
        cal->up_ratio = ratio(z->sum[IDX_PC_I], z->sum[IDX_PC_V]);
        if (!valid_ratio(cal->up_ratio)) return fail(g, ALARM_CAL_DATA);
        for (unsigned i = 0; i < HUB_PORTS; ++i) {
            z->off_mv[i] = HubVoltageMv(z->sum[vi[i]]);
            cal->port[i].offset = (int32_t)z->sum[ii[i]];
        }
        z->phase = CAL_RAW;
        return 0;
    }

    uint8_t previous = g->enabled;
    HubGuard_Sample(g, &r, now);
    if (g->alarm || g->faults) return fail(g, g->alarm ? g->alarm : ALARM_CAL_LOAD);
    /* Guard schedules the next soft start as soon as the previous one
     * settles. Cancel it before its first PWM step if we already see load. */
    if (previous && (g->enabled != previous || !g->settling) && r.pc_ma > MAX_IDLE_MA)
        return fail(g, ALARM_CAL_LOAD);
    if (g->settling || g->enabled != HUB_ALL_PORTS) return 0;
    for (unsigned i = 0; i < HUB_PORTS; ++i)
        if (r.mv[i] + 250u < r.mv[HUB_UP]) return fail(g, ALARM_CAL_LOAD);
    if (!collect(z, b)) return 0;

    if (z->phase == CAL_RAW) {
        /* Fit the unbiased startup floor at the two measured voltages. */
        for (unsigned i = 0; i < HUB_PORTS; ++i) {
            HubZero *p = &cal->port[i];
            uint32_t span = HubVoltageMv(z->sum[vi[i]]) - z->off_mv[i];
            int32_t rise = (int32_t)z->sum[ii[i]] - p->offset;
            p->slope_per_v = rise > 0 ? ((uint32_t)rise * 1000u + span / 2u) / span : 0;
            p->offset -= (int32_t)((p->slope_per_v * z->off_mv[i] + 500u) / 1000u);
        }
        BSP_ADC_PortBias(HUB_ALL_PORTS);
        z->discard = 3;  /* discard mixed and settling DMA blocks */
        z->phase = CAL_BIASED;
        return 0;
    }

    for (unsigned i = 0; i < HUB_PORTS; ++i)
        cal->port[i].ratio = ratio(z->sum[ii[i]], z->sum[vi[i]]);
    cal->p2_reference = z->sum[IDX_P2_V];
    if (!HubCalibrationValid(cal)) return fail(g, ALARM_CAL_DATA);
    HubGuard_Stop(g, ALARM_NONE);
    BSP_ADC_PortBias(0);
    z->phase = CAL_DRAIN;
    return 0;
}
