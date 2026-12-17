#ifndef HUB_VIBRATION_H
#define HUB_VIBRATION_H

#include <stdint.h>

typedef enum {
    VIBRATION_IDLE, VIBRATION_RED, VIBRATION_GREEN, VIBRATION_BLUE
} VibrationPhase;

void HubVibration_Init(void);
VibrationPhase HubVibration_Poll(uint16_t now, uint8_t allowed);

#endif
