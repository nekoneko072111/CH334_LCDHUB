#ifndef HUB_GUARD_H
#define HUB_GUARD_H

#include "hub_meter.h"

/* TIM2 is free-running at 2 kHz. Elapsed times use unsigned wraparound. */
#define HUB_TICKS(ms) ((ms) * 2u)

typedef struct {
    HubSupply supply, candidate;
    HubAlarm alarm;
    HubOcp ocp;
    uint32_t reverse_zero;
    uint16_t ramp_start, vbus_start;
    uint8_t enabled, faults, stable, waiting, ramp, settling;
    uint8_t hold_ports;  /* Commissioning: keep checking, don't start the next port. */
} HubGuard;

void HubGuard_Stop(HubGuard *g, HubAlarm alarm);
void HubGuard_Sample(HubGuard *g, const HubReading *r, uint16_t now);
void HubGuard_Ramp(HubGuard *g, uint16_t now);

#endif
