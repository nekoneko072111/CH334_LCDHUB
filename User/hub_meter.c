#include "hub_meter.h"

#define VREF_MV       3300u
#define ADC_RANGE     (4096u * ADC_SCANS)
#define SHUNT_MOHM    33u
#define INPUT_KOHM    10u
#define FEEDBACK_KOHM 15u
#define DIV_TOP_KOHM  30u
#define DIV_BOT_KOHM  10u
#define TRIP_BLOCKS   3u
#define VBUS_RC_US    750u /* (30 kOhm || 10 kOhm) * 100 nF */

#define UP_CENTER   (2048u * ADC_SCANS)

uint32_t HubVoltageMv(uint32_t sum)
{
    uint64_t num = (uint64_t)sum * VREF_MV * (DIV_TOP_KOHM + DIV_BOT_KOHM);
    uint32_t den = ADC_RANGE * DIV_BOT_KOHM;
    return (uint32_t)((num + den / 2u) / den);
}

static uint32_t bias_zero(uint32_t voltage_sum, uint32_t ratio)
{
    return ((uint64_t)voltage_sum * ratio + HUB_RATIO_SCALE / 2u) / HUB_RATIO_SCALE;
}

/* With negative-input pull-down, Vout = (1.5 + k)*Vs - 1.5*Vport.
 * Subtract k*Vport, not a fixed mV offset. The divider measures Vport/4. */
static uint32_t current_ma(int32_t delta, uint32_t ratio)
{
    if (delta <= 0) return 0;

    uint32_t gain = 4u * HUB_RATIO_SCALE * FEEDBACK_KOHM / INPUT_KOHM + ratio;
    uint64_t num = (uint64_t)delta * VREF_MV * 1000u * 4u * HUB_RATIO_SCALE;
    uint64_t den = (uint64_t)ADC_RANGE * SHUNT_MOHM * gain;
    return (uint32_t)((num + den / 2u) / den);
}

/* During soft start the voltage divider trails the OPA. For an RC filter,
 * mean(input) = mean(output) + tau * (end - start) / block_time.
 * Adjust only the zero reference, never the measured undervoltage input. */
static uint32_t ramp_reference(const AdcBlock *block, uint8_t vi, uint8_t ii,
                               uint32_t mv, uint32_t vin, uint32_t pc_ma)
{
    if (block->step[vi] <= 0 || mv >= vin) return mv;
    uint32_t rise = (uint32_t)block->step[vi] * VREF_MV * (DIV_TOP_KOHM + DIV_BOT_KOHM)
                    / (4096u * DIV_BOT_KOHM);
    if (rise < 500u) return mv;

    /* Don't discount a spike corroborated by the independent PC shunt. */
    if (pc_ma >= HUB_PC_PORT_MA) return mv;
    uint32_t lag = VBUS_RC_US - (vi - ii) * ADC_RANK_US;
    uint32_t ref = mv + rise * lag / ADC_BLOCK_US;
    return ref < vin ? ref : vin;
}

void HubMeasure(const HubCalibration *cal, const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out)
{
    static const uint8_t channel[] = { IDX_P1_I, IDX_P2_I, IDX_P3_I };
    static const uint8_t voltage[HUB_ROWS] = {
        IDX_P1_V, IDX_P2_V, IDX_P3_V, IDX_PC_V, IDX_ADP_V
    };
    for (unsigned i = 0; i < HUB_ROWS; ++i)
        out->mv[i] = HubVoltageMv(block->sum[voltage[i]]);

    uint32_t downstream = 0;
    out->bias_fault = 0;
    /* PA0 has the opposite sign. Its zero can be measured with all gates
     * off, independently of the three unknown downstream amplifiers. */
    out->pc_ma = 0;
    out->reverse_code = block->sum[IDX_PC_I];
    if (cal->up_ratio && out->reverse_code < 4090u * ADC_SCANS) {
        uint32_t zero = bias_zero(block->sum[IDX_PC_V], cal->up_ratio);
        if (out->mv[HUB_UP] >= 4200 && out->reverse_code < zero / 2u) out->bias_fault |= 8u;
        int32_t delta = (int32_t)zero - (int32_t)out->reverse_code;
        out->pc_ma = current_ma(delta, cal->up_ratio);
        int32_t centered = (int32_t)UP_CENTER - delta;
        out->reverse_code = centered < 0 ? 0u : (uint32_t)centered;
    }
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        uint8_t bit = 1u << i;
        out->ma[i] = 0;
        if (!(enabled & bit)) continue;
        uint32_t raw = block->sum[channel[i]], zero = 0, ratio = 0;
        if (biased & bit) {
            ratio = cal->port[i].ratio;
            zero = bias_zero(block->sum[voltage[i]], ratio);
            if (raw < zero / 2u) out->bias_fault |= bit;
        } else {
            uint32_t mv = out->mv[i];
            if (supply == SUPPLY_PC)
                mv = ramp_reference(block, voltage[i], channel[i], mv, out->mv[HUB_UP], out->pc_ma);
            int32_t ref = cal->port[i].offset + (int32_t)((cal->port[i].slope_per_v * mv + 500u) / 1000u);
            if (ref > 0) zero = (uint32_t)ref;
        }
        out->ma[i] = current_ma((int32_t)raw - (int32_t)zero, ratio);
        downstream += out->ma[i];
    }
    /* Board loads are tapped before the shunt; UP excludes their draw. */
    out->ma[HUB_UP] = supply == SUPPLY_PC ? downstream : 0;
    out->ma[HUB_ADP] = supply == SUPPLY_ADP ? downstream : 0;
}

void HubMeasureDisplay(const HubCalibration *cal, const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out)
{
    AdcBlock display = *block;
    if (supply == SUPPLY_PC && (enabled & biased & (1u << HUB_P2))) {
        /* Retain the bounded display-only droop correction, starting at
         * this unit's measured open-port voltage instead of a fixed VBUS. */
        const uint32_t high = cal->p2_reference, low = high - 3360u, extra = 56u;
        uint32_t v = block->sum[IDX_P2_V];
        if (v < high) {
            uint32_t drop = high - (v < low ? low : v);
            uint32_t trim = (drop * extra + (high - low) / 2u) / (high - low);
            uint32_t raw = block->sum[IDX_P2_I];
            display.sum[IDX_P2_I] = raw > trim ? raw - trim : 0;
        }
    }
    HubMeasure(cal, &display, enabled, biased, supply, out);
}

HubSupply HubSelectSupply(const HubReading *r, HubSupply current)
{
    /* Never select a considerably lower supply: the other input's body
     * diode can still conduct into the common bus with its gate off. */
    uint32_t pc = r->mv[HUB_UP], adp = r->mv[HUB_ADP];
    if (adp >= (current == SUPPLY_ADP ? 4200u : 4400u) &&
        adp + (current == SUPPLY_ADP ? 200u : 100u) >= pc) return SUPPLY_ADP;
    if (pc >= (current == SUPPLY_PC ? 4200u : 4400u)) return SUPPLY_PC;
    return SUPPLY_OFF;
}

static uint8_t exceeded(uint8_t *count, uint8_t over)
{
    *count = over ? *count + 1u : 0u;
    if (*count < TRIP_BLOCKS) return 0;
    *count = 0;
    return 1;
}

uint8_t HubTrips(HubOcp *ocp, const HubReading *r, HubSupply supply, uint8_t enabled)
{
    uint32_t single_ma = supply == SUPPLY_ADP ? 1650u : HUB_PC_PORT_MA;
    uint32_t total_ma = 0;
    uint8_t trips = 0;
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        uint8_t bit = 1u << i;
        if (enabled & bit) total_ma += r->ma[i];
        if (exceeded(&ocp->port[i], (enabled & bit) && r->ma[i] > single_ma) ||
            ((enabled & bit) && r->ma[i] >= single_ma * 2u))
            trips |= bit;
    }
    /* Downstream budgets only. Neither input has a usable total current ADC. */
    uint32_t limit = supply == SUPPLY_ADP ? 4800u : 400u;
    if (exceeded(&ocp->total, total_ma > limit) || total_ma >= 2u * limit)
        trips = HUB_ALL_PORTS;
    return trips;
}
