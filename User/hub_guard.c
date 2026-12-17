#include "hub_guard.h"
#include "bsp_power.h"

/* These are software trip points, not guarantees of reverse isolation. */
#define VBUS_OFF_MV     800u
#define VIN_HIGH_MV     5500u
#define REVERSE_MV      200u
#define REVERSE_CODES   (6u * ADC_SCANS)

void HubGuard_Stop(HubGuard *g, HubAlarm alarm)
{
    BSP_Power_AllOff();
    g->supply = SUPPLY_OFF;
    g->enabled = g->ramp = g->settling = g->stable = g->hold_ports = 0;
    g->ocp = (HubOcp){0};
    g->alarm = alarm;
}

static void start(HubGuard *g, uint8_t channel, uint16_t now)
{
    g->ramp = channel + 1u;  /* 0 means idle */
    g->ramp_start = now;
    g->settling = 1;
}

void HubGuard_Ramp(HubGuard *g, uint16_t now)
{
    if (!g->ramp) return;
    uint8_t channel = g->ramp - 1u;
    uint16_t elapsed = now - g->ramp_start;
    uint16_t duration = channel >= PWR_A ? HUB_TICKS(10) : HUB_TICKS(5);
    if (elapsed >= duration) {
        g->ramp = 0;
        elapsed = duration;
    }
    BSP_Power_SetDuty(channel, elapsed * 1000u / duration);
}

static uint8_t off_port_powered(HubGuard *g, const HubReading *r, uint16_t now)
{
    /* Allow residual VBUS charge to decay. Never try to drive an already
     * powered socket. An unplugged, high VBUS is NOT proof of reverse current. */
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        uint8_t bit = 1u << i;
        if (!(g->enabled & bit) && r->mv[i] > VBUS_OFF_MV) {
            if (g->supply != SUPPLY_OFF && !(g->faults & bit)) {
                HubGuard_Stop(g, ALARM_VBUS);
                return 1;
            }
            if (!g->waiting) {
                g->waiting = 1;
                g->vbus_start = now;
            }
            if ((uint16_t)(now - g->vbus_start) >= HUB_TICKS(2500))
                HubGuard_Stop(g, ALARM_VBUS);
            return 1;
        }
    }
    g->waiting = 0;
    return 0;
}

void HubGuard_Sample(HubGuard *g, const HubReading *r, uint16_t now)
{
    if (g->alarm) return;  /* Latched until reset, never pulse a short repeatedly. */
    if ((r->bias_fault & 8u) || (r->bias_fault && !g->settling)) {
        HubGuard_Stop(g, ALARM_ADC);
        return;
    }
    if (r->mv[HUB_UP] > VIN_HIGH_MV || r->mv[HUB_ADP] > VIN_HIGH_MV) {
        HubGuard_Stop(g, ALARM_INPUT);
        return;
    }
    if (r->reverse_code >= 4090u * ADC_SCANS) {
        HubGuard_Stop(g, ALARM_REVERSE);
        return;
    }
    HubSupply next = HubSelectSupply(r, g->supply);
    if (g->supply == SUPPLY_OFF) {
        /* Break before make: three new, stable, discharged blocks with both
         * input gates off. Do not estimate PA0 offset from a conducting path. */
        if (off_port_powered(g, r, now) || next == SUPPLY_OFF) {
            g->stable = 0;
            return;
        }
        if (g->candidate != next) {
            g->candidate = next;
            g->stable = 0;
        }
        if (++g->stable < 3u) return;
        g->reverse_zero = r->reverse_code;
        g->supply = next;
        start(g, next == SUPPLY_ADP ? PWR_A : PWR_B, now);
        return;
    }

    uint32_t vin = r->mv[g->supply == SUPPLY_ADP ? HUB_ADP : HUB_UP];
    if (r->reverse_code > g->reverse_zero + REVERSE_CODES) {
        HubGuard_Stop(g, ALARM_REVERSE);
        return;
    }
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        if (next == g->supply && r->mv[i] > vin + REVERSE_MV) {
            HubGuard_Stop(g, ALARM_REVERSE);
            return;
        }
    }

    uint8_t trips = HubTrips(&g->ocp, r, g->supply, g->enabled);
    if (trips == HUB_ALL_PORTS) {
        HubGuard_Stop(g, ALARM_TOTAL);
        return;
    }
    if (g->settling && (uint16_t)(now - g->ramp_start) >= HUB_TICKS(20))
        g->settling = 0;
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        uint8_t bit = 1u << i;
        /* A collapsed output can also saturate the current amplifier. */
        if (!g->settling && (g->enabled & bit) && r->mv[i] < 2500u) trips |= bit;
        if (trips & bit) {
            if (g->ramp == PWR_P1 + i + 1u) g->ramp = 0;
            BSP_Power_Off(PWR_P1 + i);
            g->enabled &= ~bit;
            g->faults |= bit;
        }
    }
    if (next != g->supply) {
        HubGuard_Stop(g, ALARM_NONE);
        return;
    }
    if (off_port_powered(g, r, now) || g->settling || g->hold_ports) return;
    for (unsigned i = 0; i < HUB_PORTS; ++i) {
        uint8_t bit = 1u << i;
        if ((g->enabled | g->faults) & bit) continue;
        g->enabled |= bit;
        start(g, PWR_P1 + i, now);
        break;
    }
}
