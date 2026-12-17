#include "bsp_lcd.h"
#include "font8x16.h"
#include "debug.h"

/* ===== 实物 10PIN 定义（按板上实际接线）=====
 * 1  GND
 * 2  DC     -> PA6
 * 3  CS     -> PC4
 * 4  SCL    -> PA5 (SPI1_SCK)
 * 5  SDA    -> PA7 (SPI1_MOSI)
 * 6  RESET  -> PA4
 * 7  VCC    -> 3.3V
 * 8  GND
 * 9  LEDA   -> 56R -> 5V
 * 10 LEDK   -> NMOS D，S 接 GND，G 接 PC5（高电平开背光）
 *
 * 屏幕用四线 SPI，PA6 不作 MISO。
 */
/* 监测界面和点屏版共用实测通过的 ST7789 时序。 */
#ifndef LCD_USE_V2
#define LCD_USE_V2 1
#endif

/* 仅点屏对照版反转 PC4；HUB 模式仍使用标准低有效片选。 */
#if LCD_RGB_TEST && LCD_TEST_CS_ACTIVE_HIGH
#define CS_SELECT()   GPIO_SetBits(GPIOC, GPIO_Pin_4)
#define CS_RELEASE()  GPIO_ResetBits(GPIOC, GPIO_Pin_4)
#else
#define CS_SELECT()   GPIO_ResetBits(GPIOC, GPIO_Pin_4)
#define CS_RELEASE()  GPIO_SetBits(GPIOC, GPIO_Pin_4)
#endif
#define DC_CMD()    GPIO_ResetBits(GPIOA, GPIO_Pin_6)
#define DC_DATA()   GPIO_SetBits(GPIOA, GPIO_Pin_6)
#define RST_LOW()   GPIO_ResetBits(GPIOA, GPIO_Pin_4)
#define RST_HIGH()  GPIO_SetBits(GPIOA, GPIO_Pin_4)

static void lcd_gpio_init(void)
{
    GPIO_InitTypeDef g;

    RCC_APB2PeriphClockCmd(RCC_APB2Periph_GPIOA | RCC_APB2Periph_GPIOC, ENABLE);

    /* 先设置输出锁存值，避免切换引脚模式时误选中屏幕。 */
    CS_RELEASE();
    GPIO_ResetBits(GPIOC, GPIO_Pin_5);
    RST_HIGH();
    DC_CMD();

    g.GPIO_Speed = GPIO_Speed_50MHz;
    g.GPIO_Mode = GPIO_Mode_Out_PP;
    g.GPIO_Pin  = GPIO_Pin_4 | GPIO_Pin_5;   /* PC4 CS, PC5 背光 */
    GPIO_Init(GPIOC, &g);
    g.GPIO_Pin  = GPIO_Pin_4 | GPIO_Pin_6;   /* PA4 RESET, PA6 DC */
    GPIO_Init(GPIOA, &g);

#if LCD_USE_V2
    /* PA5 空闲为高，PA7 在下降沿更新。 */
    GPIO_SetBits(GPIOA, GPIO_Pin_5);
    GPIO_ResetBits(GPIOA, GPIO_Pin_7);
#else
    RCC_APB2PeriphClockCmd(RCC_APB2Periph_SPI1 | RCC_APB2Periph_AFIO, ENABLE);
    g.GPIO_Mode = GPIO_Mode_AF_PP;
#endif
    g.GPIO_Pin  = GPIO_Pin_5 | GPIO_Pin_7;
    GPIO_Init(GPIOA, &g);
}

#if LCD_USE_V2
static uint8_t slow_init;

static inline void spi_tx(uint8_t d)
{
    uint8_t mask;
    for (mask = 0x80; mask; mask >>= 1) {
        GPIOA->BSHR = GPIO_BSHR_BR5 | ((d & mask) ? GPIO_BSHR_BS7 : GPIO_BSHR_BR7);
        if (slow_init) Delay_Us(5);
        __NOP(); __NOP(); __NOP(); __NOP();
        GPIOA->BSHR = GPIO_BSHR_BS5;
        if (slow_init) Delay_Us(5);
        __NOP(); __NOP(); __NOP(); __NOP();
    }
}

static inline void spi_wait(void) {}
#else
static void lcd_spi_init(void)
{
    SPI_InitTypeDef s;

    SPI_StructInit(&s);
    s.SPI_Direction         = SPI_Direction_1Line_Tx;
    s.SPI_Mode              = SPI_Mode_Master;
    s.SPI_DataSize          = SPI_DataSize_8b;
    s.SPI_CPOL              = SPI_CPOL_Low;             /* Mode 0 */
    s.SPI_CPHA              = SPI_CPHA_1Edge;
    s.SPI_NSS               = SPI_NSS_Soft;
    /* PCLK2 = HCLK */
    s.SPI_BaudRatePrescaler = (SystemCoreClock > 96000000u)
                            ? SPI_BaudRatePrescaler_16 : SPI_BaudRatePrescaler_8;
    s.SPI_FirstBit          = SPI_FirstBit_MSB;
    s.SPI_CRCPolynomial     = 7;
    SPI_Init(SPI1, &s);
    SPI_Cmd(SPI1, ENABLE);
}

static inline void spi_tx(uint8_t d)
{
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
    SPI_I2S_SendData(SPI1, d);
}

static inline void spi_wait(void)
{
    /* 发送缓冲区空并且最后一位已移出后，才能切换 DC / CS。 */
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) == SET);
}
#endif

static void lcd_cmd(uint8_t c)
{
    DC_CMD();
    spi_tx(c);
    spi_wait();
}

static void lcd_data(uint8_t d)
{
    DC_DATA();
    spi_tx(d);
    spi_wait();
}

static void lcd_data16(uint16_t d)
{
    DC_DATA();
    spi_tx((uint8_t)(d >> 8));
    spi_tx((uint8_t)d);
    spi_wait();
}

static void lcd_set_window(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
    lcd_cmd(0x2A); lcd_data16(x0); lcd_data16(x1);
    lcd_cmd(0x2B); lcd_data16(y0); lcd_data16(y1);
    lcd_cmd(0x2C);
}

void LCD_Backlight(uint8_t on)
{
    if (on) GPIO_SetBits(GPIOC, GPIO_Pin_5);
    else    GPIO_ResetBits(GPIOC, GPIO_Pin_5);
}

/* ===== 屏幕驱动选择 =====
 * 默认 ST7789；如果确认是 ILI9341，把下面这行改成 LCD_CTRL_ILI9341
 */
#define LCD_CTRL_ST7789    1
#define LCD_CTRL_ILI9341   2
#ifndef LCD_CTRL
#define LCD_CTRL   LCD_CTRL_ST7789
#endif

void LCD_Init(void)
{
    lcd_gpio_init();
#if LCD_RGB_TEST
    /* 两次短闪标记本版固件启动，之后只显示三色。 */
    for (unsigned i = 0; i < 2; ++i) {
        LCD_Backlight(1);
        Delay_Ms(180);
        LCD_Backlight(0);
        Delay_Ms(180);
    }
#endif
#if LCD_USE_V2
    slow_init = 1;
#else
    lcd_spi_init();
#endif

    /* 上电稳定后，在片选释放期间进行硬件复位 */
    Delay_Ms(20);
    RST_LOW();
    Delay_Ms(50);
    RST_HIGH();
    Delay_Ms(150);

    CS_SELECT();
    lcd_cmd(0x01);            /* SWRESET */
    CS_RELEASE();
    Delay_Ms(150);
    CS_SELECT();
    lcd_cmd(0x11);            /* SLPOUT */
    CS_RELEASE();
    Delay_Ms(150);

    CS_SELECT();
#if LCD_USE_V2
    /* 靠屏厂出厂参数启动，不覆盖面板电压、帧率和 Gamma。 */
    lcd_cmd(0x36); lcd_data(0x00);
    CS_RELEASE();
    CS_SELECT();
    lcd_cmd(0x3A); lcd_data(0x55);
    CS_RELEASE();
    Delay_Ms(10);
    CS_SELECT();
    lcd_cmd(0x21);
    CS_RELEASE();
    CS_SELECT();
    lcd_cmd(0x13);
    CS_RELEASE();
    Delay_Ms(10);
    CS_SELECT();
#elif (LCD_CTRL == LCD_CTRL_ILI9341)
    lcd_cmd(0xCF); lcd_data(0x00); lcd_data(0xC1); lcd_data(0x30);
    lcd_cmd(0xED); lcd_data(0x64); lcd_data(0x03); lcd_data(0x12); lcd_data(0x81);
    lcd_cmd(0xE8); lcd_data(0x85); lcd_data(0x00); lcd_data(0x78);
    lcd_cmd(0xCB); lcd_data(0x39); lcd_data(0x2C); lcd_data(0x00); lcd_data(0x34); lcd_data(0x02);
    lcd_cmd(0xF7); lcd_data(0x20);
    lcd_cmd(0xEA); lcd_data(0x00); lcd_data(0x00);
    lcd_cmd(0xC0); lcd_data(0x23);
    lcd_cmd(0xC1); lcd_data(0x10);
    lcd_cmd(0xC5); lcd_data(0x3E); lcd_data(0x28);
    lcd_cmd(0xC7); lcd_data(0x86);
    lcd_cmd(0x36); lcd_data(0x48);
    lcd_cmd(0x3A); lcd_data(0x55);
    lcd_cmd(0xB1); lcd_data(0x00); lcd_data(0x18);
    lcd_cmd(0xB6); lcd_data(0x08); lcd_data(0x82); lcd_data(0x27);
    lcd_cmd(0xF2); lcd_data(0x00);
    lcd_cmd(0x26); lcd_data(0x01);
    lcd_cmd(0xE0);
    lcd_data(0x0F); lcd_data(0x31); lcd_data(0x2B); lcd_data(0x0C);
    lcd_data(0x0E); lcd_data(0x08); lcd_data(0x4E); lcd_data(0xF1);
    lcd_data(0x37); lcd_data(0x07); lcd_data(0x10); lcd_data(0x03);
    lcd_data(0x0E); lcd_data(0x09); lcd_data(0x00);
    lcd_cmd(0xE1);
    lcd_data(0x00); lcd_data(0x0E); lcd_data(0x14); lcd_data(0x03);
    lcd_data(0x11); lcd_data(0x07); lcd_data(0x31); lcd_data(0xC1);
    lcd_data(0x48); lcd_data(0x08); lcd_data(0x0F); lcd_data(0x0C);
    lcd_data(0x31); lcd_data(0x36); lcd_data(0x0F);
#else
    /* ===== 完整 ST7789 初始化 ===== */
    lcd_cmd(0x36); lcd_data(0x00);              /* MADCTL 竖屏 */
    lcd_cmd(0x3A); lcd_data(0x55);              /* COLMOD 16bit */
    lcd_cmd(0xB2); lcd_data(0x0C); lcd_data(0x0C); lcd_data(0x00); lcd_data(0x33); lcd_data(0x33);
    lcd_cmd(0xB7); lcd_data(0x35);
    lcd_cmd(0xBB); lcd_data(0x19);
    lcd_cmd(0xC0); lcd_data(0x2C);
    lcd_cmd(0xC2); lcd_data(0x01); lcd_data(0xFF);
    lcd_cmd(0xC3); lcd_data(0x12);
    lcd_cmd(0xC4); lcd_data(0x20);
    lcd_cmd(0xC6); lcd_data(0x0F);
    lcd_cmd(0xD0); lcd_data(0xA4); lcd_data(0xA1);
    lcd_cmd(0xE0);
    lcd_data(0xD0); lcd_data(0x04); lcd_data(0x0D); lcd_data(0x11);
    lcd_data(0x13); lcd_data(0x2B); lcd_data(0x3F); lcd_data(0x54);
    lcd_data(0x4C); lcd_data(0x18); lcd_data(0x0D); lcd_data(0x0B);
    lcd_data(0x1F); lcd_data(0x23);
    lcd_cmd(0xE1);
    lcd_data(0xD0); lcd_data(0x04); lcd_data(0x0C); lcd_data(0x11);
    lcd_data(0x13); lcd_data(0x2C); lcd_data(0x3F); lcd_data(0x44);
    lcd_data(0x51); lcd_data(0x2F); lcd_data(0x1F); lcd_data(0x1F);
    lcd_data(0x20); lcd_data(0x23);
    lcd_cmd(0x21);                              /* INVON */
    lcd_cmd(0x13);                              /* NORON */
#endif

    lcd_cmd(0x29);            /* DISPON */
    CS_RELEASE();
    Delay_Ms(50);
#if LCD_USE_V2
    slow_init = 0;           /* 刷屏时 SysTick 由主循环独占 */
#endif
}

void LCD_Fill(uint16_t x, uint16_t y, uint16_t w, uint16_t h, uint16_t color)
{
    uint32_t n = (uint32_t)w * h;
    uint8_t hi = (uint8_t)(color >> 8);
    uint8_t lo = (uint8_t)color;

    if (n == 0) return;
    CS_SELECT();
    lcd_set_window(x, y, x + w - 1, y + h - 1);
    DC_DATA();
    while (n--) {
        spi_tx(hi);
        spi_tx(lo);
    }
    spi_wait();
    CS_RELEASE();
}

static void draw_char(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg, unsigned zoom)
{
    uint8_t idx = (uint8_t)ch;
    const uint8_t *bm;
    unsigned row, col;
    const unsigned w = 8u << zoom, h = 16u << zoom;

    if (x + w > LCD_W || y + h > LCD_H) return;
    if (idx < 0x20 || idx > 0x7F) idx = ' ';
    bm = font8x16[idx - 0x20];

    CS_SELECT();
    lcd_set_window(x, y, x + w - 1, y + h - 1);
    DC_DATA();
    for (row = 0; row < h; row++) {
        uint8_t b = bm[row >> zoom];
        for (col = 0; col < w; col++) {
            uint16_t c = (b & (0x80 >> (col >> zoom))) ? fg : bg;
            spi_tx((uint8_t)(c >> 8));
            spi_tx((uint8_t)c);
        }
    }
    spi_wait();
    CS_RELEASE();
}

void LCD_DrawChar(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg)
{
    draw_char(x, y, ch, fg, bg, 0);
}

void LCD_DrawChar2x(uint16_t x, uint16_t y, char ch, uint16_t fg, uint16_t bg)
{
    draw_char(x, y, ch, fg, bg, 1);
}

void LCD_DrawString(uint16_t x, uint16_t y, const char *s, uint16_t fg, uint16_t bg)
{
    while (*s) {
        LCD_DrawChar(x, y, *s, fg, bg);
        x += 8;
        s++;
    }
}
