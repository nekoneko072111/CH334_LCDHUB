#ifndef __BSP_LCD_H
#define __BSP_LCD_H

#include "ch32v30x.h"

#define LCD_W 240
#define LCD_H 320

#define RGB565(r, g, b) ((uint16_t)((((r) & 0xF8) << 8) | (((g) & 0xFC) << 3) | (((b) & 0xF8) >> 3)))

#define COLOR_BLACK  0x0000
#define COLOR_WHITE  0xFFFF
#define COLOR_RED    0xF800
#define COLOR_GREEN  0x07E0
#define COLOR_BLUE   0x001F
#define COLOR_YELLOW 0xFFE0
#define COLOR_CYAN   0x07FF
#define COLOR_GRAY   0x8410
#define COLOR_DARK   0x18E3
#define COLOR_ORANGE 0xFD20

void LCD_Init(void);
void LCD_Backlight(uint8_t on);
void LCD_Fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color);
void LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg);
void LCD_DrawChar2x(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg);
void LCD_DrawString(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg);

#endif
