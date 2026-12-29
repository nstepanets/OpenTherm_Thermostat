// === User/weact_epd.c ===
#include "weact_epd.h"
#include "board_pins.h"
#include <string.h>

// Native SSD1680 portrait buffer: 16 bytes (128 px) x 296 rows = 4,736 bytes
static uint8_t epd_fb[4736];
static uint8_t partial_count = 0;

// Custom 153-byte SSD1680 Partial-Refresh LUT (High-Contrast Fast Update, ~320 ms)
static const uint8_t ssd1680_partial_lut[153] = {
    // Phase level definitions: LUT0(W->W), LUT1(W->B), LUT2(B->W), LUT3(B->B), LUT4(VCOM)
    0x00,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x80,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x40,0x40,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x80,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,0x00,

    // Timing frames: 0x14 = 20 frames (~300 ms @ 65 Hz); increase to 0x1A if darker black needed
    0x14,0x00,0x00,0x00,0x00,0x00,0x01,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,
    0x00,0x00,0x00,0x00,0x00,0x00,0x00,

    // Frame rate & driving voltages
    0x22,0x22,0x22,0x22,0x22,0x22,
    0x17,0x41,0xA8
};

// Compact 5x7 ASCII font (0x20..0x5F, uppercase + digits + symbols = 64 chars * 5B = 320 bytes)
static const uint8_t font5x7[64][5] = {
    {0x00,0x00,0x00,0x00,0x00}, {0x00,0x00,0x5F,0x00,0x00}, {0x00,0x07,0x00,0x07,0x00}, {0x14,0x7F,0x14,0x7F,0x14},
    {0x24,0x2A,0x7F,0x2A,0x12}, {0x23,0x13,0x08,0x64,0x62}, {0x36,0x49,0x55,0x22,0x50}, {0x00,0x05,0x03,0x00,0x00},
    {0x00,0x1C,0x22,0x41,0x00}, {0x00,0x41,0x22,0x1C,0x00}, {0x14,0x08,0x3E,0x08,0x14}, {0x08,0x08,0x3E,0x08,0x08},
    {0x00,0x50,0x30,0x00,0x00}, {0x08,0x08,0x08,0x08,0x08}, {0x00,0x60,0x60,0x00,0x00}, {0x20,0x10,0x08,0x04,0x02},
    {0x3E,0x51,0x49,0x45,0x3E}, {0x00,0x42,0x7F,0x40,0x00}, {0x42,0x61,0x51,0x49,0x46}, {0x21,0x41,0x45,0x4B,0x31},
    {0x18,0x14,0x12,0x7F,0x10}, {0x27,0x45,0x45,0x45,0x39}, {0x3C,0x4A,0x49,0x49,0x30}, {0x01,0x71,0x09,0x05,0x03},
    {0x36,0x49,0x49,0x49,0x36}, {0x06,0x49,0x49,0x29,0x1E}, {0x00,0x36,0x36,0x00,0x00}, {0x00,0x56,0x36,0x00,0x00},
    {0x08,0x14,0x22,0x41,0x00}, {0x14,0x14,0x14,0x14,0x14}, {0x00,0x41,0x22,0x14,0x08}, {0x02,0x01,0x51,0x09,0x06},
    {0x32,0x49,0x79,0x41,0x3E}, {0x7E,0x11,0x11,0x11,0x7E}, {0x7F,0x49,0x49,0x49,0x36}, {0x3E,0x41,0x41,0x41,0x22},
    {0x7F,0x41,0x41,0x22,0x1C}, {0x7F,0x49,0x49,0x49,0x41}, {0x7F,0x09,0x09,0x09,0x01}, {0x3E,0x41,0x49,0x49,0x7A},
    {0x7F,0x08,0x08,0x08,0x7F}, {0x00,0x41,0x7F,0x41,0x00}, {0x20,0x40,0x41,0x3F,0x01}, {0x7F,0x08,0x14,0x22,0x41},
    {0x7F,0x40,0x40,0x40,0x40}, {0x7F,0x02,0x0C,0x02,0x7F}, {0x7F,0x04,0x08,0x10,0x7F}, {0x3E,0x41,0x41,0x41,0x3E},
    {0x7F,0x09,0x09,0x09,0x06}, {0x3E,0x41,0x51,0x21,0x5E}, {0x7F,0x09,0x19,0x29,0x46}, {0x46,0x49,0x49,0x49,0x31},
    {0x01,0x01,0x7F,0x01,0x01}, {0x3F,0x40,0x40,0x40,0x3F}, {0x1F,0x20,0x40,0x20,0x1F}, {0x3F,0x40,0x38,0x40,0x3F},
    {0x63,0x14,0x08,0x14,0x63}, {0x07,0x08,0x70,0x08,0x07}, {0x61,0x51,0x49,0x45,0x43}, {0x00,0x7F,0x41,0x41,0x00},
    {0x02,0x04,0x08,0x10,0x20}, {0x00,0x41,0x41,0x7F,0x00}, {0x04,0x02,0x01,0x02,0x04}, {0x40,0x40,0x40,0x40,0x40}
};

static void delay_ms(uint16_t ms) {
    uint32_t loops_per_ms = SystemCoreClock / 8000UL;
    while (ms--) {
        for (volatile uint32_t i = 0; i < loops_per_ms; i++);
    }
}

void epd_gpio_init(void) {
    RCC_PB2PeriphClockCmd(RCC_PB2Periph_GPIOC | RCC_PB2Periph_GPIOD |
                          RCC_PB2Periph_SPI1  | RCC_PB2Periph_AFIO, ENABLE);

    GPIO_InitTypeDef gpio = {0};
    gpio.GPIO_Speed = GPIO_Speed_30MHz;

    // SPI1 SCK (PC5) & MOSI (PC6)
    gpio.GPIO_Pin = EPD_SCK_PIN | EPD_MOSI_PIN;
    gpio.GPIO_Mode = GPIO_Mode_AF_PP;
    GPIO_Init(GPIOC, &gpio);

    // CS (PC7) idle HIGH
    gpio.GPIO_Pin = EPD_CS_PIN;
    gpio.GPIO_Mode = GPIO_Mode_Out_PP;
    GPIO_Init(GPIOC, &gpio);
    GPIO_SetBits(GPIOC, EPD_CS_PIN);

    // DC (PD2) & RST (PD3) idle HIGH
    gpio.GPIO_Pin = EPD_DC_PIN | EPD_RST_PIN;
    GPIO_Init(GPIOD, &gpio);
    GPIO_SetBits(GPIOD, EPD_DC_PIN | EPD_RST_PIN);

    // PC0 (EPD_BUSY): Input with EXTI0 wake-up
    gpio.GPIO_Pin = EPD_BUSY_PIN;
    gpio.GPIO_Mode = GPIO_Mode_IPD;
    GPIO_Init(EPD_BUSY_PORT, &gpio);

    GPIO_EXTILineConfig(GPIO_PortSourceGPIOC, GPIO_PinSource0);
    EXTI_InitTypeDef exti = {0};
    exti.EXTI_Line = EXTI_Line0;
    exti.EXTI_Mode = EXTI_Mode_Interrupt;
    exti.EXTI_Trigger = EXTI_Trigger_Falling;
    exti.EXTI_LineCmd = ENABLE;
    EXTI_Init(&exti);

    SPI_InitTypeDef spi = {0};
    spi.SPI_Direction = SPI_Direction_1Line_Tx;
    spi.SPI_Mode = SPI_Mode_Master;
    spi.SPI_DataSize = SPI_DataSize_8b;
    spi.SPI_CPOL = SPI_CPOL_Low;
    spi.SPI_CPHA = SPI_CPHA_1Edge;
    spi.SPI_NSS = SPI_NSS_Soft;
    spi.SPI_BaudRatePrescaler = SPI_BaudRatePrescaler_2; // 4 MHz SPI @ 8 MHz SYSCLK
    spi.SPI_FirstBit = SPI_FirstBit_MSB;
    SPI_Init(SPI1, &spi);
    SPI_Cmd(SPI1, ENABLE);
}

static void spi_tx(uint8_t b) {
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_TXE) == RESET);
    SPI_I2S_SendData(SPI1, b);
    while (SPI_I2S_GetFlagStatus(SPI1, SPI_I2S_FLAG_BSY) == SET);
}

static void epd_cmd(uint8_t c) {
    GPIO_ResetBits(EPD_DC_PORT, EPD_DC_PIN);
    GPIO_ResetBits(EPD_CS_PORT, EPD_CS_PIN);
    spi_tx(c);
    GPIO_SetBits(EPD_CS_PORT, EPD_CS_PIN);
}

static void epd_data(uint8_t d) {
    GPIO_SetBits(EPD_DC_PORT, EPD_DC_PIN);
    GPIO_ResetBits(EPD_CS_PORT, EPD_CS_PIN);
    spi_tx(d);
    GPIO_SetBits(EPD_CS_PORT, EPD_CS_PIN);
}

static void epd_wait_busy(void) {
    uint16_t timeout = 2500;
    while (GPIO_ReadInputDataBit(EPD_BUSY_PORT, EPD_BUSY_PIN) == Bit_SET && --timeout) {
        delay_ms(1);
    }
}

// Hardware reset wakes SSD1680 from Deep Sleep (0x10) while retaining internal RAM
static void epd_wake_hw_reset(void) {
    GPIO_ResetBits(EPD_RST_PORT, EPD_RST_PIN);
    delay_ms(10);
    GPIO_SetBits(EPD_RST_PORT, EPD_RST_PIN);
    delay_ms(10);
    epd_wait_busy();
}

// Enter Deep Sleep Mode 1 (~1 uA controller draw, RAM retained)
static void epd_enter_deep_sleep(void) {
    epd_cmd(0x10);
    epd_data(0x01);
    delay_ms(2);
}

static void epd_load_partial_lut(void) {
    epd_cmd(0x32);
    for (uint8_t i = 0; i < 153; i++) {
        epd_data(ssd1680_partial_lut[i]);
    }
    epd_cmd(0x3F); epd_data(0x22);
    epd_cmd(0x03); epd_data(0x17);
    epd_cmd(0x04); epd_data(0x41); epd_data(0xA8); epd_data(0x32);
    epd_cmd(0x2C); epd_data(0x36); // VCOM = -1.35V (tune 0x28..0x40 for cleanest contrast)
}

static void epd_set_rect(uint8_t xb0, uint8_t xb1, uint16_t y0, uint16_t y1) {
    epd_cmd(0x44); epd_data(xb0); epd_data(xb1);
    epd_cmd(0x45); epd_data(y0 & 0xFF); epd_data(y0 >> 8); epd_data(y1 & 0xFF); epd_data(y1 >> 8);
    epd_cmd(0x4E); epd_data(xb0);
    epd_cmd(0x4F); epd_data(y0 & 0xFF); epd_data(y0 >> 8);
}

static void epd_stream_rect(uint8_t cmd, uint8_t xb0, uint8_t xb1, uint16_t y0, uint16_t y1) {
    epd_set_rect(xb0, xb1, y0, y1);
    epd_cmd(cmd);
    GPIO_SetBits(EPD_DC_PORT, EPD_DC_PIN);
    GPIO_ResetBits(EPD_CS_PORT, EPD_CS_PIN);
    for (uint16_t y = y0; y <= y1; y++) {
        for (uint8_t xb = xb0; xb <= xb1; xb++) {
            spi_tx(epd_fb[y * 16 + xb]);
        }
    }
    GPIO_SetBits(EPD_CS_PORT, EPD_CS_PIN);
}

// Landscape (296x128, origin top-left) -> Native SSD1680 (128x296) pixel mapping
static void gfx_pixel(int16_t lx, int16_t ly, bool black) {
    if (lx < 0 || lx >= 296 || ly < 0 || ly >= 128) return;
    uint16_t nx = (uint16_t)(127 - ly);
    uint16_t ny = (uint16_t)lx;
    uint16_t idx = ny * 16 + (nx >> 3);
    uint8_t  bit = 0x80 >> (nx & 7);
    if (black) epd_fb[idx] &= ~bit; // SSD1680: 0 = black, 1 = white
    else       epd_fb[idx] |= bit;
}

static void gfx_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool black) {
    for (int16_t yy = y; yy < y + h; yy++)
        for (int16_t xx = x; xx < x + w; xx++)
            gfx_pixel(xx, yy, black);
}

static void gfx_text(int16_t x, int16_t y, const char *s, uint8_t scale, bool black) {
    while (*s) {
        char c = *s++;
        if (c >= 'a' && c <= 'z') c -= 32;
        if (c < 0x20 || c > 0x5F) c = ' ';
        const uint8_t *glyph = font5x7[c - 0x20];
        for (uint8_t col = 0; col < 5; col++) {
            uint8_t line = glyph[col];
            for (uint8_t row = 0; row < 7; row++) {
                if (line & (1 << row)) {
                    gfx_fill_rect(x + col * scale, y + row * scale, scale, scale, black);
                }
            }
        }
        x += 6 * scale;
    }
}

static void fmt_temp_x10(char *buf, int16_t t_x10, bool show_plus) {
    int idx = 0;
    if (t_x10 < 0) { buf[idx++] = '-'; t_x10 = -t_x10; }
    else if (show_plus) { buf[idx++] = '+'; }
    int16_t whole = t_x10 / 10;
    int16_t frac  = t_x10 % 10;
    if (whole >= 10) buf[idx++] = '0' + (whole / 10);
    buf[idx++] = '0' + (whole % 10);
    buf[idx++] = '.';
    buf[idx++] = '0' + frac;
    buf[idx]   = '\0';
}

static void epd_commit_full(void) {
    epd_wake_hw_reset();
    epd_cmd(0x12); epd_wait_busy();
    epd_cmd(0x01); epd_data(0x27); epd_data(0x01); epd_data(0x00);
    epd_cmd(0x11); epd_data(0x03);
    epd_cmd(0x3C); epd_data(0x05);
    epd_cmd(0x18); epd_data(0x80);
    epd_stream_rect(0x26, 0, 15, 0, 295);
    epd_stream_rect(0x24, 0, 15, 0, 295);
    epd_cmd(0x22); epd_data(0xF7);
    epd_cmd(0x20); epd_wait_busy();
    epd_enter_deep_sleep();
    partial_count = 0;
}

static void epd_commit_partial_all(void) {
    epd_wake_hw_reset();
    epd_cmd(0x3C); epd_data(0x80); // Border Hi-Z (no border flash)
    epd_cmd(0x01); epd_data(0x27); epd_data(0x01); epd_data(0x00);
    epd_cmd(0x11); epd_data(0x03);
    epd_cmd(0x21); epd_data(0x00); epd_data(0x80); // Normal polarity: 1=White, 0=Black
    epd_load_partial_lut();

    epd_stream_rect(0x24, 0, 15, 0, 295); // Write updated menu frame to 0x24
    epd_cmd(0x22); epd_data(0xC7);        // Fast partial update (~320 ms, no negative flash)
    epd_cmd(0x20); epd_wait_busy();

    epd_stream_rect(0x26, 0, 15, 0, 295); // Sync 0x26 Old RAM for next edit
    epd_enter_deep_sleep();
    partial_count++;
}

void epd_render_main(const thermostat_cfg_t *cfg, bool bme_ok, int16_t t_room_x10,
                     uint8_t hum_pct, const ot_status_t *st, bool partial_target_only) {
    char buf[16];

    if (partial_target_only && partial_count < 15) {
        // Target box in landscape: X=180..295, Y=24..71 -> native xb=7..12 (48px), y=180..295
        epd_wake_hw_reset();
        epd_cmd(0x3C); epd_data(0x80);
        epd_cmd(0x01); epd_data(0x27); epd_data(0x01); epd_data(0x00);
        epd_cmd(0x11); epd_data(0x03);
        epd_load_partial_lut();

        gfx_fill_rect(180, 24, 116, 48, false);
        gfx_text(184, 27, "TARGET", 1, true);
        fmt_temp_x10(buf, cfg->t_setpoint_x10, false);
        gfx_text(188, 41, buf, 3, true);

        epd_stream_rect(0x24, 7, 12, 180, 295); // Write new target pixels into 0x24
        epd_cmd(0x22); epd_data(0xC7);          // Custom high-contrast partial LUT
        epd_cmd(0x20); epd_wait_busy();

        epd_stream_rect(0x26, 7, 12, 180, 295); // Sync 0x26 for next partial comparison
        epd_enter_deep_sleep();
        partial_count++;
        return;
    }

    memset(epd_fb, 0xFF, sizeof(epd_fb)); // Clear to white

    // Top status bar
    gfx_fill_rect(0, 21, 296, 2, true);
    gfx_text(6, 7, st->ch_active ? "CH:ON" : "CH:OFF", 1, true);
    buf[0] = '0' + (st->modulation_pct / 10);
    buf[1] = '0' + (st->modulation_pct % 10);
    buf[2] = '%'; buf[3] = '\0';
    gfx_text(58, 7, buf, 1, true);

    gfx_fill_rect(226, 3, 66, 15, true);
    buf[0] = 'C'; buf[1] = 'U'; buf[2] = ':';
    buf[3] = (cfg->curve_cu == 10) ? '1' : ('0' + cfg->curve_cu);
    buf[4] = (cfg->curve_cu == 10) ? '0' : ' ';
    buf[5] = 'O'; buf[6] = 'F'; buf[7] = ':';
    buf[8] = '0' + (cfg->offset_of_x10 / 100);
    buf[9] = '0' + ((cfg->offset_of_x10 / 10) % 10);
    buf[10] = '\0';
    gfx_text(229, 7, buf, 1, false);

    // Vertical divider
    gfx_fill_rect(176, 23, 2, 81, true);

    // Left: Room Temp (or "--.-" when BME280 disconnected)
    gfx_text(8, 27, "ROOM TEMP", 1, true);
    if (bme_ok) {
        fmt_temp_x10(buf, t_room_x10, false);
        gfx_text(12, 46, buf, 6, true);
        gfx_text(158, 46, "C", 2, true);
    } else {
        gfx_text(12, 46, "--.-", 6, true);
    }

    // Right-Top: Target
    gfx_text(184, 27, "TARGET", 1, true);
    fmt_temp_x10(buf, cfg->t_setpoint_x10, false);
    gfx_text(188, 41, buf, 3, true);

    // Right-Bottom: Outdoor ID 27
    gfx_fill_rect(178, 72, 118, 1, true);
    gfx_text(184, 76, "OUTDOOR", 1, true);
    if (st->outdoor_valid) {
        fmt_temp_x10(buf, st->t_outdoor_x10, true);
        gfx_text(188, 88, buf, 2, true);
    } else {
        gfx_text(188, 88, "N/A", 2, true);
    }

    // Bottom bar
    gfx_fill_rect(0, 104, 296, 2, true);
    gfx_text(8, 112, "RH:", 1, true);
    if (bme_ok) {
        buf[0] = '0' + (hum_pct / 10); buf[1] = '0' + (hum_pct % 10); buf[2] = '%'; buf[3] = '\0';
        gfx_text(30, 112, buf, 1, true);
    } else {
        gfx_text(30, 112, "--%", 1, true);
    }
    gfx_text(110, 112, st->bus_ok ? "OT:OK" : "OT:ERR", 1, true);
    gfx_text(200, 112, "HOLD 3S:SETUP", 1, true);

    epd_commit_full();
}

void epd_render_menu(const thermostat_cfg_t *cfg, uint8_t sel, bool partial) {
    char val[8];
    memset(epd_fb, 0xFF, sizeof(epd_fb));
    gfx_fill_rect(0, 0, 296, 20, true);
    gfx_text(8, 6, "WEATHER CURVE SETUP (CU / OF)", 1, false);

    const char *names[4] = {"CU CURVE", "OF OFFSET", "RI TRIM", "HI MAX"};
    int16_t vals[4] = {cfg->curve_cu, cfg->offset_of_x10 / 10, cfg->room_influence, cfg->flow_max_x10 / 10};

    for (uint8_t i = 0; i < 4; i++) {
        int16_t y = 26 + i * 20;
        bool s = (i == sel);
        if (s) gfx_fill_rect(4, y - 2, 150, 16, true);
        gfx_text(8, y + 2, names[i], 1, !s);
        val[0] = (vals[i] >= 10) ? ('0' + vals[i] / 10) : ' ';
        val[1] = '0' + (vals[i] % 10);
        val[2] = '\0';
        gfx_text(132, y + 2, val, 1, !s);
    }

    // Live Curve Graph on right (X: 175..285, Y: 28..95)
    gfx_fill_rect(175, 28, 1, 68, true);
    gfx_fill_rect(175, 95, 110, 1, true);
    for (int16_t dx = 0; dx <= 100; dx += 5) {
        int32_t t_flow = (cfg->offset_of_x10 / 10) + ((int32_t)cfg->curve_cu * (dx * 4)) / 40;
        if (t_flow > (cfg->flow_max_x10 / 10)) t_flow = (cfg->flow_max_x10 / 10);
        int16_t py = 95 - (int16_t)(t_flow - 20);
        if (py < 28) py = 28;
        gfx_fill_rect(176 + dx, py, 2, 2, true);
    }

    gfx_fill_rect(0, 108, 296, 1, true);
    gfx_text(8, 114, "TURN:EDIT  CLICK:NEXT  HOLD:SAVE", 1, true);

    if (partial && partial_count < 20) {
        epd_commit_partial_all();
    } else {
        epd_commit_full();
    }
}

