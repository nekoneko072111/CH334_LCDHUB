#ifndef HUB_CALIBRATION_H
#define HUB_CALIBRATION_H

#include "hub_guard.h"

typedef enum { CAL_OFF, CAL_RAW, CAL_BIASED, CAL_DRAIN } HubCalPhase;

typedef struct {
    HubCalPhase phase;
    uint16_t elapsed;
    uint8_t count, discard;
    uint32_t sum[ADC_NUM], first[ADC_NUM];
    uint32_t off_mv[HUB_PORTS];
    uint32_t off_pc_i, off_pc_mv, peak_window_ma;
    uint8_t suspect, drain_blocks, reference_ma;
} HubAutoZero;

uint8_t HubCalibrationValid(const HubCalibration *cal);
/* Called once per DMA block on a unit with no saved calibration. Returns
 * true only after a valid measurement and shutdown of all five gates. */
uint8_t HubAutoZero_Sample(HubAutoZero *z, HubCalibration *cal, HubGuard *g,
                           const AdcBlock *b, uint16_t now);

#endif
