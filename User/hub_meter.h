#ifndef HUB_METER_H
#define HUB_METER_H

#include "bsp_adc.h"

enum { HUB_P1, HUB_P2, HUB_P3, HUB_UP, HUB_ADP, HUB_ROWS };
#define HUB_PORTS 3
#define HUB_ALL_PORTS 0x07u

typedef enum { SUPPLY_OFF, SUPPLY_PC, SUPPLY_ADP } HubSupply;
typedef enum {
    ALARM_NONE, ALARM_VBUS, ALARM_REVERSE, ALARM_INPUT, ALARM_TOTAL, ALARM_ADC
} HubAlarm;

typedef struct {
    uint32_t mv[HUB_ROWS];
    uint32_t ma[HUB_ROWS];
    uint32_t reverse_code;
    uint8_t bias_fault;
} HubReading;

typedef struct {
    uint8_t port[HUB_PORTS];
    uint8_t total;
} HubOcp;

uint8_t HubMeter_Bind(uint32_t id0, uint32_t id1);
void HubMeasure(const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out);
void HubMeasureDisplay(const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out);
HubSupply HubSelectSupply(const HubReading *r, HubSupply current);
uint8_t HubTrips(HubOcp *ocp, const HubReading *r, HubSupply supply, uint8_t enabled);

#endif
