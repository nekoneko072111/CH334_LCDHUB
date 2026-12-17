#include "hub_calibration.h"

#define WINDOW_BLOCKS 32u
#define DISCHARGED_MV 200u
#define MAX_IDLE_MA   25u
#define MAX_REF_RISE_MV 20u
#define CONFIRM_BLOCKS 3u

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

/* Empty-board captures: PC0 rose by 171 summed counts while PA0 only
 * fell by 45. The voltage-corrected estimate alone then reports 45 mA.
 * Only a small positive reference shift can qualify for a second check.
 * The instantaneous upstream trip always uses the original estimate. */
static uint32_t raw_drop_ma(const HubAutoZero *z, const HubCalibration *cal,
                            const AdcBlock *b)
{
    int32_t drop = (int32_t)z->off_pc_i - (int32_t)b->sum[IDX_PC_I];
    return HubCurrentMa(drop, cal->up_ratio);
}

/* At switch-off an external load stops drawing through the PC shunt.
 * Check blocks 2 and 3 while the output capacitors are still charged,
 * not the mixed first block or the final discharged voltage. Reject a
 * real current step or fast discharge; never learn either as offset. */
static uint8_t check_release(HubAutoZero *z, HubGuard *g, const HubReading *r)
{
    if (++z->drain_blocks == 1u) return 0;
    if (r->pc_ma + MAX_IDLE_MA < z->peak_window_ma) return fail(g, ALARM_CAL_LOAD);
    for (unsigned i = 0; i < HUB_PORTS; ++i)
        if (r->mv[i] * 5u < HubVoltageMv(z->sum[vi[i]]) * 3u)
            return fail(g, ALARM_CAL_LOAD);
    if (z->drain_blocks == 3u) BSP_ADC_PortBias(0);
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
        if (z->phase == CAL_DRAIN) {
            if (r.reverse_code >= 4090u * ADC_SCANS) return fail(g, ALARM_ADC);
            if (z->peak_window_ma > MAX_IDLE_MA && z->drain_blocks < 3u)
                return check_release(z, g, &r);
        }
        for (unsigned i = 0; i < HUB_PORTS; ++i) {
            if (r.mv[i] > DISCHARGED_MV) {
                z->count = 0;
                if (z->elapsed > 1250u) return fail(g, ALARM_VBUS);
                return 0;
            }
        }
        if (z->phase == CAL_DRAIN) return ++z->count >= 3u;
        if (!collect(z, b)) return 0;
        z->off_pc_i = z->sum[IDX_PC_I];
        z->off_pc_mv = HubVoltageMv(z->sum[IDX_PC_V]);
        cal->up_ratio = ratio(z->sum[IDX_PC_I], z->sum[IDX_PC_V]);
        if (!valid_ratio(cal->up_ratio)) return fail(g, ALARM_CAL_DATA);
        for (unsigned i = 0; i < HUB_PORTS; ++i) {
            z->off_mv[i] = HubVoltageMv(z->sum[vi[i]]);
            cal->port[i].offset = (int32_t)z->sum[ii[i]];
        }
        z->phase = CAL_RAW;
        return 0;
    }

    uint8_t low = 0;
    for (unsigned i = 0; i < HUB_PORTS; ++i)
        if ((g->enabled & (1u << i)) && r.mv[i] + 250u < r.mv[HUB_UP]) low |= 1u << i;
    uint8_t previous = g->enabled;
    uint32_t raw_ma = raw_drop_ma(z, cal, b);
    uint8_t loaded = r.pc_ma > MAX_IDLE_MA &&
        (r.mv[HUB_UP] > z->off_pc_mv + MAX_REF_RISE_MV ||
         (raw_ma > MAX_IDLE_MA && r.pc_ma > z->reference_ma + MAX_IDLE_MA));
    g->hold_ports = previous && (low || loaded);
    HubGuard_Sample(g, &r, now);
    if (g->alarm) return fail(g, g->alarm);
    if (g->faults) return fail(g, ALARM_CAL_PORT);
    /* Freeze only the voltage correction observed at the accepted P1
     * plateau, never the PA0 current itself. P2/P3 cannot accumulate
     * extra allowances. Final release and hard trips stay unadjusted. */
    if (previous == 1u && g->enabled == 3u && r.pc_ma > raw_ma) {
        uint32_t shift = r.pc_ma - raw_ma;
        z->reference_ma = shift < MAX_IDLE_MA ? shift : MAX_IDLE_MA;
    }
    if (!g->hold_ports) z->suspect = 0;
    if (g->settling) return 0;
    if (g->hold_ports) {
        z->count = 0;
        if (++z->suspect < CONFIRM_BLOCKS) return 0;
        g->faults = low;
        return fail(g, low ? ALARM_CAL_PORT : ALARM_CAL_LOAD);
    }
    if (g->enabled != HUB_ALL_PORTS) return 0;
    if (!collect(z, b)) return 0;

    AdcBlock mean = { .sum = { [IDX_PC_I] = z->sum[IDX_PC_I], [IDX_PC_V] = z->sum[IDX_PC_V] } };
    HubMeasure(cal, &mean, 0, 0, g->supply, &r);
    if (r.pc_ma > z->peak_window_ma) z->peak_window_ma = r.pc_ma;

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
    if (z->peak_window_ma <= MAX_IDLE_MA) BSP_ADC_PortBias(0);
    z->phase = CAL_DRAIN;
    return 0;
}
