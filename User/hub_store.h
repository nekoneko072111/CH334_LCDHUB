#ifndef HUB_STORE_H
#define HUB_STORE_H

#include "hub_meter.h"

uint8_t HubStore_Load(HubCalibration *cal);
uint8_t HubStore_Save(const HubCalibration *cal);

#endif
