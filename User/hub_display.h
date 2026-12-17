#ifndef HUB_DISPLAY_H
#define HUB_DISPLAY_H

#include "hub_meter.h"
#include "hub_vibration.h"

void HubDisplay_Init(void);
void HubDisplay_Update(const HubReading *r, HubSupply supply, uint8_t faults, HubAlarm alarm);
void HubDisplay_CalStopped(const HubReading *r, uint8_t faults, HubAlarm alarm);
void HubDisplay_DrawOne(VibrationPhase phase);

#endif
