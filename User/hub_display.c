#include "hub_display.h"
#include "bsp_lcd.h"
#include <stdio.h>
#include <string.h>

#define BG       RGB565(8, 15, 17)
#define LINE     RGB565(47, 65, 67)
#define MUTED    RGB565(159, 184, 184)
#define OUTPUT   RGB565(63, 217, 203)
#define UPSTREAM RGB565(118, 191, 255)
#define ADAPTER  RGB565(255, 194, 88)
#define GREEN    RGB565(136, 241, 157)
#define ALERT    RGB565(255, 95, 84)

enum { SOURCE = 2 * HUB_ROWS, POWER, STATUS, FIELD_COUNT };
typedef struct {
    uint8_t x, width;
    uint16_t y, color;
    char next[14], shown[14];
} Field;

static Field fields[FIELD_COUNT];
static unsigned pending;
static VibrationPhase phase;
static uint16_t rows_left;
static uint8_t fixed_item, fixed_char;

/* Keep each SPI transfer no larger than a normal 16x32 glyph. */
static void fill_strip(uint16_t color)
{
    rows_left -= 2;
    LCD_Fill(0, rows_left, LCD_W, 2, color);
}

static void put(unsigned index, uint16_t color, const char *text)
{
    Field *f = &fields[index];
    if (f->color != color) memset(f->shown, 0, f->width);
    f->color = color;
    for (unsigned i = 0; i < f->width; ++i) f->next[i] = *text ? *text++ : ' ';
}

static uint8_t draw_fixed(void)
{
    static const struct {
        uint8_t x, y;
        const char *text;
    } header[] = {
        {8, 2, "USB HUB"}, {8, 42, "PORT"}, {64, 42, "VOLTAGE V"}, {152, 42, "CURRENT mA"}
    };
    static const char *const names[] = { "P1", "P2", "P3", "UP", "ADP" };
    const unsigned headers = sizeof header / sizeof header[0];
    if (fixed_item < headers) {
        const char *text = header[fixed_item].text;
        unsigned x = header[fixed_item].x, y = header[fixed_item].y;
        if (!fixed_item) LCD_DrawChar2x(x + fixed_char * 16, y, text[fixed_char], COLOR_WHITE, BG);
        else LCD_DrawChar(x + fixed_char * 8, y, text[fixed_char], MUTED, BG);
        if (text[++fixed_char]) return 1;
    } else if (fixed_item == headers) {
        LCD_Fill(8, 36, 224, 2, OUTPUT);
    } else {
        unsigned i = fixed_item - headers - 1;
        if (i >= HUB_ROWS) return 0;
        unsigned y = 62 + 44 * i;
        uint16_t color = i == HUB_UP ? UPSTREAM : (i == HUB_ADP ? ADAPTER : OUTPUT);
        if (names[i][fixed_char]) {
            LCD_DrawChar2x(8 + fixed_char * 16, y, names[i][fixed_char], color, BG);
            ++fixed_char;
            return 1;
        }
        LCD_Fill(8, y + 37, 224, 1, LINE);
    }
    fixed_char = 0;
    ++fixed_item;
    return 1;
}

void HubDisplay_Init(void)
{
    LCD_Fill(0, 0, LCD_W, LCD_H, BG);
    while (draw_fixed()) {}
    for (unsigned i = 0; i < HUB_ROWS; ++i) {
        unsigned y = 62 + 44 * i;
        fields[2 * i] = (Field){ .x = 56, .y = y, .width = 5 };
        fields[2 * i + 1] = (Field){ .x = 152, .y = y, .width = 5 };
    }
    fields[SOURCE] = (Field){ .x = 152, .y = 10, .width = 10 };
    fields[POWER]  = (Field){ .x = 8, .y = 290, .width = 14 };
    fields[STATUS] = (Field){ .x = 136, .y = 290, .width = 12 };
    pending = FIELD_COUNT;
}

static void put_voltage(unsigned i, uint32_t mv, uint16_t color)
{
    char buf[16];
    uint32_t cv = (mv + 5u) / 10u;
    snprintf(buf, sizeof buf, "%2lu.%02lu", (unsigned long)(cv / 100u), (unsigned long)(cv % 100u));
    put(2 * i, color, buf);
}

void HubDisplay_Update(const HubReading *r, HubSupply supply, uint8_t faults, HubAlarm alarm)
{
    static const char *const alarms[] = {
        [ALARM_VBUS] = "   VBUS HIGH", [ALARM_REVERSE] = "   BACKFEED",
        [ALARM_INPUT] = "    VIN HIGH", [ALARM_TOTAL] = "   TOTAL OCP",
        [ALARM_ADC] = "   ADC ERROR", [ALARM_CAL_SOURCE] = "     PC ONLY",
        [ALARM_CAL_LOAD] = " UNPLUG LOAD", [ALARM_CAL_DATA] = "   CAL ERROR",
        [ALARM_FLASH] = " FLASH ERROR", [ALARM_CAL_PORT] = "  CHECK VBUS"
    };
    char buf[24];
    uint32_t mw = 0;
    for (unsigned i = 0; i < HUB_ROWS; ++i) {
        uint8_t fault = faults & (1u << i);
        if (!r) {
            put(2 * i, MUTED, "  ---");
            put(2 * i + 1, MUTED, "  ---");
            continue;
        }
        put_voltage(i, r->mv[i], fault ? ALERT : COLOR_WHITE);
        if (i == HUB_UP || i == HUB_ADP) {
            /* UP: measured downstream share plus unknown board draw.
             * ADP: estimated from the three outputs, not a fifth shunt. */
            if (r->ma[i] <= 9999u)
                snprintf(buf, sizeof buf, i == HUB_UP ? "%4lu+" : "~%4lu", (unsigned long)r->ma[i]);
            else strcpy(buf, "   OL");
            put(2 * i + 1, i == HUB_UP ? UPSTREAM : ADAPTER, buf);
        } else {
            snprintf(buf, sizeof buf, "%5lu", (unsigned long)r->ma[i]);
            put(2 * i + 1, fault ? ALERT : GREEN, buf);
        }
        if (i < HUB_PORTS) mw += (r->mv[i] * r->ma[i] + 500u) / 1000u;
    }

    if (supply == SUPPLY_ADP) put(SOURCE, ADAPTER, " ADP POWER");
    else if (supply == SUPPLY_PC) put(SOURCE, UPSTREAM, "  PC POWER");
    else put(SOURCE, MUTED, "   STANDBY");

    uint32_t cw = (mw + 5u) / 10u;
    snprintf(buf, sizeof buf, "OUT %lu.%02lu W", (unsigned long)(cw / 100u), (unsigned long)(cw % 100u));
    put(POWER, COLOR_WHITE, r ? buf : alarm ? "CYCLE POWER" : "OUT --.-- W");
    if (alarm == ALARM_CAL_PORT && faults) {
        snprintf(buf, sizeof buf, "LOW%s%s%s", faults & 1 ? " P1" : "",
                 faults & 2 ? " P2" : "", faults & 4 ? " P3" : "");
        put(STATUS, ALERT, buf);
    } else if (alarm) put(STATUS, ALERT, alarms[alarm]);
    else if (!r) put(STATUS, ADAPTER, " CALIBRATING");
    else if (faults) {
        snprintf(buf, sizeof buf, "OCP%s%s%s", faults & 1 ? " P1" : "",
                 faults & 2 ? " P2" : "", faults & 4 ? " P3" : "");
        put(STATUS, ALERT, buf);
    } else if (supply == SUPPLY_OFF) put(STATUS, MUTED, "   WAIT VBUS");
    else put(STATUS, GREEN, "      NORMAL");
    pending = 0;
}

void HubDisplay_CalStopped(const HubReading *r, uint8_t faults, HubAlarm alarm)
{
    /* Voltages are still measured. There is no valid current zero yet. */
    HubDisplay_Update(NULL, SUPPLY_OFF, faults, alarm);
    for (unsigned i = 0; i < HUB_ROWS; ++i) put_voltage(i, r->mv[i], MUTED);
}

static uint8_t draw_field(unsigned index)
{
    Field *f = &fields[index];
    for (unsigned i = 0; i < f->width; ++i) {
        if (f->shown[i] == f->next[i]) continue;
        if (index < SOURCE) LCD_DrawChar2x(f->x + 16 * i, f->y, f->next[i], f->color, BG);
        else LCD_DrawChar(f->x + 8 * i, f->y, f->next[i], f->color, BG);
        f->shown[i] = f->next[i];
        return 1;
    }
    return 0;
}

void HubDisplay_DrawOne(VibrationPhase requested)
{
    static const uint16_t colors[] = { BG, COLOR_RED, COLOR_GREEN, COLOR_BLUE };
    if (phase != requested) {
        phase = requested;
        rows_left = LCD_H;
        if (phase == VIBRATION_IDLE) {
            /* Keep live values accumulated during the test; only the LCD copy is stale. */
            fixed_item = fixed_char = pending = 0;
            for (unsigned i = 0; i < FIELD_COUNT; ++i)
                memset(fields[i].shown, 0, sizeof fields[i].shown);
        }
    }
    if (phase != VIBRATION_IDLE) {
        if (rows_left) fill_strip(colors[phase]);
        return;
    }
    /* Clear bottom-up so an alarm is visible before the rest is restored. */
    if (rows_left && rows_left <= fields[STATUS].y && draw_field(STATUS)) return;
    if (rows_left) {
        fill_strip(BG);
        return;
    }
    if (draw_fixed()) return;
    while (pending < FIELD_COUNT) {
        if (draw_field(pending)) return;
        ++pending;
    }
}
