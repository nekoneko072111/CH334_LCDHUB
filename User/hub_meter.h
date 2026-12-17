#ifndef HUB_METER_H
#define HUB_METER_H

#include "bsp_adc.h"

enum { HUB_P1, HUB_P2, HUB_P3, HUB_UP, HUB_ADP, HUB_ROWS };
#define HUB_PORTS 3
#define HUB_ALL_PORTS 0x07u

typedef enum { SUPPLY_OFF, SUPPLY_PC, SUPPLY_ADP } HubSupply;
typedef enum {
    ALARM_NONE, ALARM_VBUS, ALARM_REVERSE, ALARM_INPUT, ALARM_TOTAL, ALARM_ADC,
    ALARM_CAL_SOURCE, ALARM_CAL_LOAD, ALARM_CAL_DATA, ALARM_FLASH, ALARM_CAL_PORT
} HubAlarm;

typedef struct {
    int32_t offset;
    uint32_t slope_per_v;
    uint32_t ratio;
} HubZero;

typedef struct {
    HubZero port[HUB_PORTS];
    uint32_t up_ratio;
    uint32_t p2_reference;
} HubCalibration;

typedef struct {
    uint32_t mv[HUB_ROWS];
    uint32_t ma[HUB_ROWS];
    uint32_t reverse_code;
    uint32_t pc_ma;  /* Independent PC shunt, used while learning port zeros. */
    uint8_t bias_fault;
} HubReading;

typedef struct {
    uint8_t port[HUB_PORTS];
    uint8_t total;
} HubOcp;

#define HUB_RATIO_SCALE 100000u
#define HUB_PC_PORT_MA 350u
uint32_t HubVoltageMv(uint32_t sum);
uint32_t HubCurrentMa(int32_t delta, uint32_t ratio);
void HubMeasure(const HubCalibration *cal, const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out);
void HubMeasureDisplay(const HubCalibration *cal, const AdcBlock *block, uint8_t enabled, uint8_t biased, HubSupply supply, HubReading *out);
HubSupply HubSelectSupply(const HubReading *r, HubSupply current);
uint8_t HubTrips(HubOcp *ocp, const HubReading *r, HubSupply supply, uint8_t enabled);

#endif
