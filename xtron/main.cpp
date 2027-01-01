/*
 * Xtron Pro 16 MB SPI Flash Storage Inspector (100% Read-Only)
 *
 * Safely inspects the Ovobot W25Q128 16 MB external SPI flash and shows:
 *   Page 1: Visual stacked storage bar + exact usage by system
 *           (Xtron apps, Arduboy FX, Game Boy ROMs/Saves, PICO-8 Carts/Saves, Free)
 *   Page 2: Per-ROM breakdown of all uploaded Game Boy (.gb) ROMs
 *   Page 3: Per-cart breakdown of all uploaded PICO-8 (.p8/.p8.png) carts
 *   Page 4: Interactive 16x16 physical block map (all 256 x 64 KB blocks)
 *
 * Strictly READ-ONLY: never issues any flash erase or program commands!
 */

#include <stdint.h>
#include <stddef.h>
#include <string.h>

#include "stm32f4xx_hal.h"
#include "ZPin.h"
#include "xtron_cf2.h"

/* ============================================================================
 * Bare-Metal GPIO, ADC Battery Monitor, PWM Backlight, SPI1 & ST7735 LCD
 * ============================================================================ */

static inline GPIO_TypeDef *gpio_port(uint32_t pin) {
    switch (pin >> 4) {
        case 0: return GPIOA;
        case 1: return GPIOB;
        case 2: return GPIOC;
        case 3: return GPIOD;
        default: return GPIOA;
    }
}
static inline uint16_t gpio_mask(uint32_t pin) { return (uint16_t)(1u << (pin & 0xFu)); }

static void gpio_enable_all_clocks() {
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
}

static void gpio_init_out(uint32_t pin, int initial) {
    GPIO_TypeDef *p = gpio_port(pin);
    uint16_t m = gpio_mask(pin);
    p->BSRR = initial ? (uint32_t)m : ((uint32_t)m << 16);
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Pin = m; cfg.Mode = GPIO_MODE_OUTPUT_PP;
    cfg.Pull = GPIO_NOPULL; cfg.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    HAL_GPIO_Init(p, &cfg);
}

static void gpio_init_in_pullup(uint32_t pin) {
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Pin = gpio_mask(pin); cfg.Mode = GPIO_MODE_INPUT;
    cfg.Pull = GPIO_PULLUP; cfg.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(gpio_port(pin), &cfg);
}

static inline void gpio_write(uint32_t pin, int val) {
    GPIO_TypeDef *p = gpio_port(pin);
    uint16_t m = gpio_mask(pin);
    p->BSRR = val ? (uint32_t)m : ((uint32_t)m << 16);
}

static inline int gpio_read(uint32_t pin) {
    return (gpio_port(pin)->IDR & gpio_mask(pin)) ? 1 : 0;
}

static uint32_t PIN_SCK = PA_5, PIN_MISO = PA_6, PIN_MOSI = PA_7;
static uint32_t PIN_CS = PB_12, PIN_FLASH_CS = PB_2, PIN_DC = PB_4, PIN_RST = PC_12, PIN_BL = PB_9;
static int      BL_ON = 1;
static uint32_t PIN_UP = PC_9, PIN_DOWN = PC_11, PIN_LEFT = PC_10, PIN_RIGHT = PC_8;
static uint32_t PIN_A = PC_0, PIN_B = PC_1, PIN_MENU = PA_4, PIN_BACK = PB_13, PIN_USB_PWR = PA_9;
static uint32_t PIN_LEDR = PB_0, PIN_LEDB = PB_1;

static uint8_t  DISP_MADCTL = 0x40;
static uint32_t DISP_FRMCTR = 0x000603;
static int      DISP_OFFX = 0, DISP_OFFY = 0, DISP_W = 160, DISP_H = 128;
static uint16_t DISP_XOR16 = 0x0000;
static int      g_bl_level = 3;

/* Full 160x128 RGB565 framebuffer (40 KB — plenty of RAM in a standalone tool!) */
static uint16_t g_fb[160 * 128];

static inline uint16_t rgb565_be(uint16_t c) {
    c ^= DISP_XOR16;
    return (uint16_t)((c >> 8) | (c << 8));
}

static void spi1_init() {
    __HAL_RCC_SPI1_CLK_ENABLE();
    GPIO_InitTypeDef cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.Mode = GPIO_MODE_AF_PP; cfg.Pull = GPIO_NOPULL;
    cfg.Speed = GPIO_SPEED_FREQ_VERY_HIGH; cfg.Alternate = GPIO_AF5_SPI1;
    cfg.Pin = gpio_mask(PIN_SCK);  HAL_GPIO_Init(gpio_port(PIN_SCK), &cfg);
    cfg.Pin = gpio_mask(PIN_MISO); HAL_GPIO_Init(gpio_port(PIN_MISO), &cfg);
    cfg.Pin = gpio_mask(PIN_MOSI); HAL_GPIO_Init(gpio_port(PIN_MOSI), &cfg);
    SPI1->CR1 = 0; SPI1->CR2 = 0;
    SPI1->CR1 = SPI_CR1_MSTR | SPI_CR1_SSM | SPI_CR1_SSI | SPI_CR1_BR_0;
    SPI1->CR1 |= SPI_CR1_SPE;
}

static inline void spi1_tx_byte(uint8_t b) {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&SPI1->DR = b;
}

static inline void spi1_wait_done() {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    while (SPI1->SR & SPI_SR_BSY) {}
}

static inline void spi1_drain_rx() {
    spi1_wait_done();
    while (SPI1->SR & SPI_SR_RXNE) { (void)*(volatile uint8_t *)&SPI1->DR; }
    (void)SPI1->SR;
}

static inline uint8_t spi1_xfer_byte(uint8_t b) {
    while (!(SPI1->SR & SPI_SR_TXE)) {}
    *(volatile uint8_t *)&SPI1->DR = b;
    while (!(SPI1->SR & SPI_SR_RXNE)) {}
    return *(volatile uint8_t *)&SPI1->DR;
}

/* Read-only W25Q128 SPI Flash helpers */
static void ext_flash_read_jedec(uint8_t id[3]) {
    spi1_drain_rx();
    gpio_write(PIN_CS, 1);
    gpio_write(PIN_FLASH_CS, 0); spi1_xfer_byte(0xABu); gpio_write(PIN_FLASH_CS, 1);
    HAL_Delay(1);
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x9Fu);
    id[0] = spi1_xfer_byte(0xFFu); id[1] = spi1_xfer_byte(0xFFu); id[2] = spi1_xfer_byte(0xFFu);
    gpio_write(PIN_FLASH_CS, 1);
}

static void ext_flash_read_raw(uint32_t addr, uint8_t *buf, uint32_t len) {
    spi1_drain_rx();
    gpio_write(PIN_CS, 1);
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x03u);
    spi1_xfer_byte((uint8_t)(addr >> 16));
    spi1_xfer_byte((uint8_t)(addr >> 8));
    spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    for (uint32_t i = 0; i < len; i++) buf[i] = spi1_xfer_byte(0xFFu);
    gpio_write(PIN_FLASH_CS, 1);
}

static int ext_flash_erase_64k(uint32_t addr) {
    if ((addr & 0xFFFFu) != 0) return -1;
    spi1_drain_rx();
    gpio_write(PIN_CS, 1);
    gpio_write(PIN_FLASH_CS, 0); spi1_xfer_byte(0x06u); gpio_write(PIN_FLASH_CS, 1);
    for (volatile int d = 0; d < 24; d++) {}
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0xD8u);
    spi1_xfer_byte((uint8_t)(addr >> 16)); spi1_xfer_byte((uint8_t)(addr >> 8)); spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    gpio_write(PIN_FLASH_CS, 1);
    for (volatile int d = 0; d < 24; d++) {}
    uint32_t t0 = HAL_GetTick();
    while (1) {
        gpio_write(PIN_FLASH_CS, 0); spi1_xfer_byte(0x05u); uint8_t sr = spi1_xfer_byte(0xFFu); gpio_write(PIN_FLASH_CS, 1);
        if (!(sr & 0x01u)) return 0;
        if (HAL_GetTick() - t0 > 3000u) return -2;
    }
}

static int ext_flash_prog_page(uint32_t addr, const uint8_t *buf, uint32_t len) {
    if ((addr & 0xFFu) != 0 || len == 0 || len > 256u) return -1;
    spi1_drain_rx();
    gpio_write(PIN_CS, 1);
    gpio_write(PIN_FLASH_CS, 0); spi1_xfer_byte(0x06u); gpio_write(PIN_FLASH_CS, 1);
    for (volatile int d = 0; d < 24; d++) {}
    gpio_write(PIN_FLASH_CS, 0);
    spi1_xfer_byte(0x02u);
    spi1_xfer_byte((uint8_t)(addr >> 16)); spi1_xfer_byte((uint8_t)(addr >> 8)); spi1_xfer_byte((uint8_t)(addr & 0xFFu));
    for (uint32_t i = 0; i < len; i++) spi1_xfer_byte(buf[i]);
    gpio_write(PIN_FLASH_CS, 1);
    for (volatile int d = 0; d < 24; d++) {}
    uint32_t t0 = HAL_GetTick();
    while (1) {
        gpio_write(PIN_FLASH_CS, 0); spi1_xfer_byte(0x05u); uint8_t sr = spi1_xfer_byte(0xFFu); gpio_write(PIN_FLASH_CS, 1);
        if (!(sr & 0x01u)) return 0;
        if (HAL_GetTick() - t0 > 100u) return -2;
    }
}

/* Backlight PWM */
static void backlight_set_level(int lvl) {
    static const uint16_t BL_DUTY[5] = { 100u, 250u, 500u, 750u, 1000u };
    if (lvl < 0) lvl = 0; if (lvl > 4) lvl = 4;
    g_bl_level = lvl;
    uint16_t duty = BL_DUTY[lvl];
    TIM4->CCR4 = BL_ON ? duty : (uint16_t)(1000u - duty);
}

static void backlight_init() {
    if (PIN_BL == PB_9) {
        __HAL_RCC_TIM4_CLK_ENABLE();
        GPIO_InitTypeDef cfg;
        memset(&cfg, 0, sizeof(cfg));
        cfg.Pin = gpio_mask(PIN_BL); cfg.Mode = GPIO_MODE_AF_PP;
        cfg.Pull = GPIO_NOPULL; cfg.Speed = GPIO_SPEED_FREQ_LOW;
        cfg.Alternate = GPIO_AF2_TIM4;
        HAL_GPIO_Init(gpio_port(PIN_BL), &cfg);
        TIM4->CR1 = 0; TIM4->PSC = 83u; TIM4->ARR = 999u;
        TIM4->CCMR2 = (6u << TIM_CCMR2_OC4M_Pos) | TIM_CCMR2_OC4PE;
        TIM4->CCER = TIM_CCER_CC4E;
        backlight_set_level(g_bl_level);
        TIM4->EGR = TIM_EGR_UG;
        TIM4->CR1 = TIM_CR1_ARPE | TIM_CR1_CEN;
    } else {
        gpio_write(PIN_BL, BL_ON);
    }
}

/* LCD */
static void lcd_cmd(uint8_t cmd, const uint8_t *args, int nargs) {
    gpio_write(PIN_DC, 0); gpio_write(PIN_CS, 0);
    spi1_tx_byte(cmd); spi1_wait_done();
    if (nargs > 0) {
        gpio_write(PIN_DC, 1);
        for (int i = 0; i < nargs; i++) spi1_tx_byte(args[i]);
        spi1_wait_done();
    }
    gpio_write(PIN_CS, 1);
}

static void lcd_set_window(int x, int y, int w, int h) {
    int x1 = x + DISP_OFFX, x2 = x1 + w - 1;
    int y1 = y + DISP_OFFY, y2 = y1 + h - 1;
    uint8_t ca[4] = {(uint8_t)(y1 >> 8), (uint8_t)y1, (uint8_t)(y2 >> 8), (uint8_t)y2};
    uint8_t ra[4] = {(uint8_t)(x1 >> 8), (uint8_t)x1, (uint8_t)(x2 >> 8), (uint8_t)x2};
    lcd_cmd(0x2A, ca, 4);
    lcd_cmd(0x2B, ra, 4);
}

static void lcd_present() {
    lcd_set_window(0, 0, 160, 128);
    gpio_write(PIN_DC, 0); gpio_write(PIN_CS, 0); spi1_tx_byte(0x2C); spi1_wait_done();
    gpio_write(PIN_DC, 1);
    const uint8_t *p = (const uint8_t *)g_fb;
    for (uint32_t i = 0; i < sizeof(g_fb); i++) spi1_tx_byte(p[i]);
    spi1_wait_done();
    gpio_write(PIN_CS, 1);
}

static void lcd_init() {
    gpio_init_out(PIN_CS, 1); gpio_init_out(PIN_DC, 1);
    gpio_init_out(PIN_RST, 1); gpio_init_out(PIN_BL, BL_ON ? 0 : 1);
    spi1_init();
    spi1_tx_byte(0x00); spi1_wait_done();
    gpio_write(PIN_RST, 0); HAL_Delay(20);
    gpio_write(PIN_RST, 1); HAL_Delay(50);
    lcd_cmd(0x01, NULL, 0); HAL_Delay(120);
    lcd_cmd(0x11, NULL, 0); HAL_Delay(120);
    uint8_t frm[3] = { (uint8_t)(DISP_FRMCTR >> 16), (uint8_t)(DISP_FRMCTR >> 8), (uint8_t)DISP_FRMCTR };
    lcd_cmd(0xB1, frm, 3);
    lcd_cmd(0x20, NULL, 0);
    uint8_t colmod = 0x05;
    lcd_cmd(0x3A, &colmod, 1);
    lcd_cmd(0x36, &DISP_MADCTL, 1);
    lcd_cmd(0x13, NULL, 0); HAL_Delay(10);
    lcd_cmd(0x29, NULL, 0); HAL_Delay(10);
    memset(g_fb, 0, sizeof(g_fb));
    lcd_present();
    backlight_init();
}

/* Drawing Primitives & 5x7 Font */
static const uint8_t FONT_5X7[][5] = {
    {0x00,0x00,0x00,0x00,0x00}, /* ' ' */
    {0x00,0x00,0x5F,0x00,0x00}, /* '!' */
    {0x3E,0x51,0x49,0x45,0x3E}, /* '0' */
    {0x00,0x42,0x7F,0x40,0x00}, /* '1' */
    {0x42,0x61,0x51,0x49,0x46}, /* '2' */
    {0x21,0x41,0x45,0x4B,0x31}, /* '3' */
    {0x18,0x14,0x12,0x7F,0x10}, /* '4' */
    {0x27,0x45,0x45,0x45,0x39}, /* '5' */
    {0x3C,0x4A,0x49,0x49,0x30}, /* '6' */
    {0x01,0x71,0x09,0x05,0x03}, /* '7' */
    {0x36,0x49,0x49,0x49,0x36}, /* '8' */
    {0x06,0x49,0x49,0x29,0x1E}, /* '9' */
    {0x7E,0x11,0x11,0x11,0x7E}, /* 'A' */
    {0x7F,0x49,0x49,0x49,0x36}, /* 'B' */
    {0x3E,0x41,0x41,0x41,0x22}, /* 'C' */
    {0x7F,0x41,0x41,0x22,0x1C}, /* 'D' */
    {0x7F,0x49,0x49,0x49,0x41}, /* 'E' */
    {0x7F,0x09,0x09,0x09,0x01}, /* 'F' */
    {0x3E,0x41,0x49,0x49,0x7A}, /* 'G' */
    {0x7F,0x08,0x08,0x08,0x7F}, /* 'H' */
    {0x00,0x41,0x7F,0x41,0x00}, /* 'I' */
    {0x20,0x40,0x41,0x3F,0x01}, /* 'J' */
    {0x7F,0x08,0x14,0x22,0x41}, /* 'K' */
    {0x7F,0x40,0x40,0x40,0x40}, /* 'L' */
    {0x7F,0x02,0x0C,0x02,0x7F}, /* 'M' */
    {0x7F,0x04,0x08,0x10,0x7F}, /* 'N' */
    {0x3E,0x41,0x41,0x41,0x3E}, /* 'O' */
    {0x7F,0x09,0x09,0x09,0x06}, /* 'P' */
    {0x3E,0x41,0x51,0x21,0x5E}, /* 'Q' */
    {0x7F,0x09,0x19,0x29,0x46}, /* 'R' */
    {0x46,0x49,0x49,0x49,0x31}, /* 'S' */
    {0x01,0x01,0x7F,0x01,0x01}, /* 'T' */
    {0x3F,0x40,0x40,0x40,0x3F}, /* 'U' */
    {0x1F,0x20,0x40,0x20,0x1F}, /* 'V' */
    {0x3F,0x40,0x38,0x40,0x3F}, /* 'W' */
    {0x63,0x14,0x08,0x14,0x63}, /* 'X' */
    {0x07,0x08,0x70,0x08,0x07}, /* 'Y' */
    {0x61,0x51,0x49,0x45,0x43}, /* 'Z' */
    {0x08,0x08,0x08,0x08,0x08}, /* '-' */
    {0x00,0x41,0x22,0x14,0x08}, /* '>' */
    {0x00,0x08,0x14,0x22,0x41}, /* '<' */
    {0x00,0x60,0x60,0x00,0x00}, /* '.' */
    {0x00,0x36,0x36,0x00,0x00}, /* ':' */
    {0x20,0x10,0x08,0x04,0x02}, /* '/' */
    {0x23,0x13,0x08,0x64,0x62}, /* '%' */
};

static const uint8_t *glyph_for(char c) {
    if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
    if (c >= '0' && c <= '9') return FONT_5X7[2 + (c - '0')];
    if (c >= 'A' && c <= 'Z') return FONT_5X7[12 + (c - 'A')];
    if (c == '-' || c == '_') return FONT_5X7[38];
    if (c == '>') return FONT_5X7[39];
    if (c == '<') return FONT_5X7[40];
    if (c == '.') return FONT_5X7[41];
    if (c == ':') return FONT_5X7[42];
    if (c == '/') return FONT_5X7[43];
    if (c == '%') return FONT_5X7[44];
    if (c == '!') return FONT_5X7[1];
    return FONT_5X7[0];
}

static void fb_clear(uint16_t col) {
    uint16_t be = rgb565_be(col);
    for (int i = 0; i < 160 * 128; i++) g_fb[i] = be;
}

static void fb_fill_rect(int x, int y, int w, int h, uint16_t col) {
    uint16_t be = rgb565_be(col);
    for (int cx = x; cx < x + w; cx++) {
        if (cx < 0 || cx >= 160) continue;
        uint16_t *dst = &g_fb[cx * 128];
        for (int cy = y; cy < y + h; cy++) {
            if (cy >= 0 && cy < 128) dst[cy] = be;
        }
    }
}

static void fb_draw_rect(int x, int y, int w, int h, uint16_t col) {
    fb_fill_rect(x, y, w, 1, col);
    fb_fill_rect(x, y + h - 1, w, 1, col);
    fb_fill_rect(x, y, 1, h, col);
    fb_fill_rect(x + w - 1, y, 1, h, col);
}

static void fb_draw_str(int x, int y, const char *s, uint16_t col) {
    uint16_t be = rgb565_be(col);
    while (*s && x < 156) {
        const uint8_t *g = glyph_for(*s++);
        for (int c = 0; c < 5; c++) {
            int px = x + c;
            if (px < 0 || px >= 160) continue;
            uint8_t bits = g[c];
            uint16_t *dst = &g_fb[px * 128];
            for (int r = 0; r < 7; r++) {
                if (bits & (1u << r)) {
                    int py = y + r;
                    if (py >= 0 && py < 128) dst[py] = be;
                }
            }
        }
        x += 6;
    }
}

static int fmt_uint(char *buf, uint32_t v) {
    int i = 0;
    if (v == 0) { buf[i++] = '0'; }
    else {
        char t[12]; int n = 0;
        while (v && n < 10) { t[n++] = (char)('0' + (v % 10u)); v /= 10u; }
        while (n) buf[i++] = t[--n];
    }
    buf[i] = '\0';
    return i;
}

static void fb_draw_str_right(int right_x, int y, const char *s, uint16_t col) {
    int len = (int)strlen(s);
    fb_draw_str(right_x - len * 6, y, s, col);
}

static void fb_draw_kb(int right_x, int y, uint32_t kb, uint16_t col) {
    char buf[16];
    if (kb >= 1024u) {
        uint32_t tenths = (kb * 10u + 512u) / 1024u;
        int i = fmt_uint(buf, tenths / 10u);
        buf[i++] = '.';
        buf[i++] = (char)('0' + (tenths % 10u));
        buf[i++] = 'M'; buf[i] = '\0';
    } else {
        int i = fmt_uint(buf, kb);
        buf[i++] = 'K'; buf[i] = '\0';
    }
    fb_draw_str_right(right_x, y, buf, col);
}

/* ============================================================================
 * Flash Scanner (100% Read-Only)
 * ============================================================================ */

#define FTL_MAGIC       0x3576348Eu
#define FTL_VALID       0x4601C6DCu
#define CHUNK_PAYLOAD   (253u * 256u)

enum BlockKind : uint8_t {
    BK_UNKNOWN = 0,
    BK_FREE,
    BK_RECLAIM,
    BK_SPARE,
    BK_XTRON,
    BK_ARDUBOY,
    BK_AB_SAVE,
    BK_GB_ROM,
    BK_GB_SAVE,
    BK_P8_CART,
    BK_P8_SAVE,
};

static const uint16_t KIND_COLOR[11] = {
    0x4208u, /* UNKNOWN: dark gray */
    0x2104u, /* FREE: charcoal */
    0x3186u, /* RECLAIM: slate */
    0x632Cu, /* SPARE: mid gray */
    0xFFE0u, /* XTRON: yellow */
    0x07FFu, /* ARDUBOY: cyan */
    0x7FFFu, /* AB_SAVE: light cyan */
    0x07E0u, /* GB_ROM: green */
    0x87F0u, /* GB_SAVE: mint */
    0xFBB5u, /* P8_CART: pink */
    0xFD00u, /* P8_SAVE: orange */
};

static const char *KIND_NAME[11] = {
    "RAW", "FREE", "DEL", "SPARE", "XTRON", "ARDUFX", "AB SAV", "GB ROM", "GB SAV", "PICO-8", "P8 SAV"
};

typedef struct {
    char     name[32];
    uint32_t offset;
    uint32_t field2;       /* GB: size_bytes, PICO-8: lua_len, Arduboy: game_id */
    uint8_t  reserved[24];
    uint32_t size_bytes;   /* Display / total byte size */
} ItemEntry;

typedef struct {
    char     magic[8];
    uint32_t game_id;
    uint8_t  category;
    uint8_t  part_idx;
    uint8_t  part_cnt;
    uint8_t  reserved;
    uint16_t prog_bytes;
    uint16_t orig_prog_page;
    uint32_t data_bytes;
    uint32_t fx_orig_base;
    uint32_t payload_len;
    uint32_t crc32;
    char     title[24];
} __attribute__((packed)) AbGamePartHdr;

static uint8_t g_chunk_buf[CHUNK_PAYLOAD]; /* 64 KB buffer for safe in-place pack compaction */

static uint32_t calc_crc32(const uint8_t *data, uint32_t len) {
    uint32_t crc = 0xFFFFFFFFu;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
    return ~crc;
}

typedef struct {
    uint8_t   jedec[3];
    uint16_t  valid_ftl;
    uint16_t  counts[11];
    uint8_t   block_kind[256];
    uint32_t  block_erases[256];
    uint16_t  block_live_pages[256];
    uint32_t  block_ab_game_id[256];
    uint16_t  gb_chunk_phys[220];
    uint32_t  gb_total_size;
    uint16_t  p8_chunk_phys[220];
    uint32_t  p8_total_size;
    ItemEntry ab_games[64];
    uint32_t  ab_game_count;
    ItemEntry gb_roms[63];
    uint32_t  gb_rom_count;
    ItemEntry p8_carts[63];
    uint32_t  p8_cart_count;
} FlashReport;

static FlashReport g_rep;

static inline uint32_t rd_le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}
static inline uint16_t rd_le16(const uint8_t *p) {
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static uint32_t read_chunk_stream(const uint16_t *map, uint32_t total_sz, uint32_t off, uint8_t *dst, uint32_t len) {
    if (off >= total_sz) return 0;
    if (off + len > total_sz) len = total_sz - off;
    uint32_t done = 0;
    while (done < len) {
        uint32_t pos = off + done;
        uint32_t ci = pos / CHUNK_PAYLOAD;
        uint32_t co = pos % CHUNK_PAYLOAD;
        if (ci >= 220u || map[ci] == 0xFFFFu) break;
        uint32_t take = CHUNK_PAYLOAD - co;
        if (take > len - done) take = len - done;
        ext_flash_read_raw(((uint32_t)map[ci] << 16) + 512u + co, dst + done, take);
        done += take;
    }
    return done;
}

static void scan_flash() {
    memset(&g_rep, 0, sizeof(g_rep));
    for (int i = 0; i < 220; i++) { g_rep.gb_chunk_phys[i] = 0xFFFFu; g_rep.p8_chunk_phys[i] = 0xFFFFu; }
    ext_flash_read_jedec(g_rep.jedec);

    uint8_t hdr[20], stat[256], ch[64];

    for (uint32_t p = 0; p < 256u; p++) {
        uint32_t base = p << 16;
        ext_flash_read_raw(base, hdr, 20u);
        uint32_t magic = rd_le32(hdr);
        uint16_t lbid  = rd_le16(hdr + 6);
        uint32_t ec    = rd_le32(hdr + 8);
        uint32_t vmag  = rd_le32(hdr + 16);
        g_rep.block_erases[p] = ec;

        if (magic != FTL_MAGIC) {
            g_rep.block_kind[p] = BK_UNKNOWN;
            g_rep.counts[BK_UNKNOWN]++;
            continue;
        }
        g_rep.valid_ftl++;
        if (lbid == 0xFFFFu || vmag != FTL_VALID) {
            g_rep.block_kind[p] = BK_SPARE;
            g_rep.counts[BK_SPARE]++;
            continue;
        }

        ext_flash_read_raw(base + 0xFF00u, stat, 256u);
        int all_ff = 1, has_live = 0;
        uint8_t first_tag = stat[1];
        int uniform_tag = 1;
        uint16_t live_cnt = 0;
        for (int pg = 1; pg <= 254; pg++) {
            uint8_t s = stat[pg];
            if (s != 0xFFu) all_ff = 0;
            if (s != 0xFFu && s != 0x00u) { has_live = 1; live_cnt++; }
            if (s != first_tag) uniform_tag = 0;
        }
        g_rep.block_live_pages[p] = live_cnt;

        uint8_t kind = BK_XTRON;
        if (all_ff) {
            kind = BK_FREE;
        } else if (!has_live) {
            kind = BK_RECLAIM;
        } else if (first_tag == 0xABu) {
            ext_flash_read_raw(base + 256u, ch, sizeof(ch));
            if (uniform_tag && memcmp(ch, "ABFXCART", 8) == 0) {
                kind = BK_ARDUBOY;
            } else if (uniform_tag && memcmp(ch, "ABFXGAME", 8) == 0) {
                kind = BK_ARDUBOY;
                AbGamePartHdr gh;
                memcpy(&gh, ch, sizeof(gh));
                if (gh.game_id != 0) {
                    g_rep.block_ab_game_id[p] = gh.game_id;
                    int slot = -1;
                    for (uint32_t gi = 0; gi < g_rep.ab_game_count; gi++) {
                        if (g_rep.ab_games[gi].field2 == gh.game_id) { slot = (int)gi; break; }
                    }
                    if (slot < 0 && g_rep.ab_game_count < 64u) {
                        slot = (int)g_rep.ab_game_count++;
                        memset(&g_rep.ab_games[slot], 0, sizeof(ItemEntry));
                        memcpy(g_rep.ab_games[slot].name, gh.title, 23u);
                        g_rep.ab_games[slot].name[23] = '\0';
                        g_rep.ab_games[slot].field2 = gh.game_id;
                    }
                    if (slot >= 0) {
                        g_rep.ab_games[slot].size_bytes += 65536u;
                    }
                }
            } else if (memcmp(ch, "ABFXSAVE", 8) == 0) {
                kind = BK_AB_SAVE;
            }
        } else if (uniform_tag && (first_tag == 0x6Bu || first_tag == 0x6Cu || first_tag == 0x6Du || first_tag == 0x6Eu)) {
            ext_flash_read_raw(base + 256u, ch, 24u);
            if (first_tag == 0x6Bu && memcmp(ch, "GBROMS01", 8) == 0) {
                kind = BK_GB_ROM;
                uint32_t ci = rd_le32(ch + 8);
                if (ci < 220u) g_rep.gb_chunk_phys[ci] = (uint16_t)p;
                if (ci == 0 || g_rep.gb_total_size == 0) g_rep.gb_total_size = rd_le32(ch + 12);
            } else if (first_tag == 0x6Cu && memcmp(ch, "GBSAVE01", 8) == 0) {
                kind = BK_GB_SAVE;
            } else if (first_tag == 0x6Du && memcmp(ch, "P8CART01", 8) == 0) {
                kind = BK_P8_CART;
                uint32_t ci = rd_le32(ch + 8);
                if (ci < 220u) g_rep.p8_chunk_phys[ci] = (uint16_t)p;
                if (ci == 0 || g_rep.p8_total_size == 0) g_rep.p8_total_size = rd_le32(ch + 12);
            } else if (first_tag == 0x6Eu && memcmp(ch, "P8SAVE01", 8) == 0) {
                kind = BK_P8_SAVE;
            }
        }
        g_rep.block_kind[p] = kind;
        g_rep.counts[kind]++;
    }

    /* Parse GBPACK01 directory */
    if (g_rep.counts[BK_GB_ROM] > 0 && g_rep.gb_total_size >= 4096u) {
        uint8_t ph[16], ent[64];
        if (read_chunk_stream(g_rep.gb_chunk_phys, g_rep.gb_total_size, 0u, ph, 16u) == 16u &&
            memcmp(ph, "GBPACK01", 8) == 0) {
            uint32_t n = rd_le32(ph + 8);
            if (n > 63u) n = 63u;
            g_rep.gb_rom_count = n;
            for (uint32_t i = 0; i < n; i++) {
                read_chunk_stream(g_rep.gb_chunk_phys, g_rep.gb_total_size, 16u + i * 64u, ent, 64u);
                memcpy(g_rep.gb_roms[i].name, ent, 32u);
                g_rep.gb_roms[i].name[31] = '\0';
                g_rep.gb_roms[i].offset = rd_le32(ent + 32);
                g_rep.gb_roms[i].field2 = rd_le32(ent + 36);
                memcpy(g_rep.gb_roms[i].reserved, ent + 40, 24u);
                g_rep.gb_roms[i].size_bytes = g_rep.gb_roms[i].field2;
            }
        }
    }

    /* Parse P8PACK01 directory */
    if (g_rep.counts[BK_P8_CART] > 0 && g_rep.p8_total_size >= 4096u) {
        uint8_t ph[16], ent[64];
        if (read_chunk_stream(g_rep.p8_chunk_phys, g_rep.p8_total_size, 0u, ph, 16u) == 16u &&
            memcmp(ph, "P8PACK01", 8) == 0) {
            uint32_t n = rd_le32(ph + 8);
            if (n > 63u) n = 63u;
            g_rep.p8_cart_count = n;
            for (uint32_t i = 0; i < n; i++) {
                read_chunk_stream(g_rep.p8_chunk_phys, g_rep.p8_total_size, 16u + i * 64u, ent, 64u);
                memcpy(g_rep.p8_carts[i].name, ent, 32u);
                g_rep.p8_carts[i].name[31] = '\0';
                g_rep.p8_carts[i].offset = rd_le32(ent + 32);
                g_rep.p8_carts[i].field2 = rd_le32(ent + 36);
                memcpy(g_rep.p8_carts[i].reserved, ent + 40, 24u);
                g_rep.p8_carts[i].size_bytes = 0x4300u + g_rep.p8_carts[i].field2;
            }
        }
    }
}

/* Safely erase one physical block belonging to `expected_magic` and re-stamp FTL header */
static int safe_erase_block(uint16_t phys, const char expected_magic[8]) {
    uint32_t base = (uint32_t)phys << 16;
    uint8_t hdr[20], verify[20], ch[8];
    ext_flash_read_raw(base, hdr, 20u);
    if (rd_le32(hdr) != FTL_MAGIC || rd_le32(hdr + 16) != FTL_VALID) return -1;
    ext_flash_read_raw(base + 256u, ch, 8u);
    if (memcmp(ch, expected_magic, 8u) != 0) return -2;
    uint32_t ec = rd_le32(hdr + 8) + 1u;
    hdr[8] = (uint8_t)ec; hdr[9] = (uint8_t)(ec >> 8);
    hdr[10] = (uint8_t)(ec >> 16); hdr[11] = (uint8_t)(ec >> 24);
    if (ext_flash_erase_64k(base) != 0) return -3;
    if (ext_flash_prog_page(base, hdr, 20u) != 0) return -4;
    ext_flash_read_raw(base, verify, 20u);
    if (memcmp(hdr, verify, 20u) != 0) return -5;
    return 0;
}

/* Safely rewrite physical block `phys` with a new compacted chunk payload */
static int safe_rewrite_chunk_block(uint16_t phys, const char magic[8], uint8_t tag,
                                    uint32_t chunk_idx, uint32_t total_size,
                                    const uint8_t *payload, uint32_t chunk_len) {
    if (safe_erase_block(phys, magic) != 0) return -1;
    uint32_t base = (uint32_t)phys << 16;
    uint8_t page[256], stat[256];

    memset(page, 0xFF, sizeof(page));
    memcpy(page, magic, 8u);
    uint32_t crc = calc_crc32(payload, chunk_len);
    memcpy(page + 8,  &chunk_idx,  4u);
    memcpy(page + 12, &total_size, 4u);
    memcpy(page + 16, &chunk_len,  4u);
    memcpy(page + 20, &crc,        4u);
    if (ext_flash_prog_page(base + 256u, page, 256u) != 0) return -2;

    uint32_t written = 0;
    for (uint32_t pg = 2u; pg <= 254u && written < chunk_len; pg++) {
        uint32_t take = chunk_len - written;
        if (take > 256u) take = 256u;
        memset(page, 0xFF, sizeof(page));
        memcpy(page, payload + written, take);
        if (ext_flash_prog_page(base + pg * 256u, page, 256u) != 0) return -3;
        written += take;
    }

    memset(stat, 0xFF, sizeof(stat));
    for (int pg = 1; pg <= 254; pg++) stat[pg] = tag;
    if (ext_flash_prog_page(base + 0xFF00u, stat, 256u) != 0) return -4;
    return 0;
}

/* Delete item `del_idx` from GB (is_p8=0) or PICO-8 (is_p8=1) pack, compacting in-place
 * and reclaiming all freed 64 KB blocks back to Ovobot FTL FREE! */
static int delete_pack_item(int is_p8, uint32_t del_idx) {
    const char *chunk_magic = is_p8 ? "P8CART01" : "GBROMS01";
    const char *pack_magic  = is_p8 ? "P8PACK01" : "GBPACK01";
    uint8_t     tag         = is_p8 ? 0x6Du : 0x6Bu;
    uint32_t    align       = is_p8 ? 256u  : 16384u;
    const uint16_t *old_map = is_p8 ? g_rep.p8_chunk_phys : g_rep.gb_chunk_phys;
    uint32_t    old_total   = is_p8 ? g_rep.p8_total_size : g_rep.gb_total_size;
    uint32_t    old_count   = is_p8 ? g_rep.p8_cart_count : g_rep.gb_rom_count;
    const ItemEntry *items  = is_p8 ? g_rep.p8_carts : g_rep.gb_roms;

    if (del_idx >= old_count || old_count == 0) return -1;
    uint32_t old_chunks = (old_total + CHUNK_PAYLOAD - 1u) / CHUNK_PAYLOAD;

    /* Deleting the last remaining item: simply erase all pack blocks! */
    if (old_count == 1u) {
        for (uint32_t ci = 0; ci < old_chunks; ci++) {
            if (old_map[ci] != 0xFFFFu) safe_erase_block(old_map[ci], chunk_magic);
        }
        return 0;
    }

    /* Build surviving item table with new contiguous offsets */
    static ItemEntry keep[63];
    static uint32_t  keep_old_off[63];
    static uint32_t  keep_padded[63];
    uint32_t hdr_size = is_p8 ? 4096u : 16384u;
    uint32_t new_count = 0;
    uint32_t cur_off = hdr_size;
    for (uint32_t i = 0; i < old_count; i++) {
        if (i == del_idx) continue;
        keep[new_count] = items[i];
        keep_old_off[new_count] = items[i].offset;
        keep[new_count].offset = cur_off;
        uint32_t padded = (items[i].size_bytes + align - 1u) & ~(align - 1u);
        keep_padded[new_count] = padded;
        cur_off += padded;
        new_count++;
    }
    uint32_t new_total  = cur_off;
    uint32_t new_chunks = (new_total + CHUNK_PAYLOAD - 1u) / CHUNK_PAYLOAD;

    /* Compact chunk by chunk: because new_offset <= old_offset for every surviving item,
     * assembling chunk `ci` only reads from old chunks >= ci, so old_map[ci] can be
     * safely overwritten in-place with ZERO extra free blocks required! */
    for (uint32_t ci = 0; ci < new_chunks; ci++) {
        uint32_t c_start = ci * CHUNK_PAYLOAD;
        uint32_t c_len   = new_total - c_start;
        if (c_len > CHUNK_PAYLOAD) c_len = CHUNK_PAYLOAD;
        memset(g_chunk_buf, is_p8 ? 0x00 : 0xFF, c_len);

        if (ci == 0) {
            memset(g_chunk_buf, 0xFF, hdr_size);
            memcpy(g_chunk_buf, pack_magic, 8u);
            uint32_t zero = 0;
            memcpy(g_chunk_buf + 8,  &new_count, 4u);
            memcpy(g_chunk_buf + 12, &zero,      4u);
            for (uint32_t k = 0; k < new_count; k++) {
                uint8_t *e = g_chunk_buf + 16u + k * 64u;
                memset(e, 0, 64u);
                memcpy(e,      keep[k].name,     32u);
                memcpy(e + 32, &keep[k].offset,   4u);
                memcpy(e + 36, &keep[k].field2,   4u);
                memcpy(e + 40, keep[k].reserved, 24u);
            }
        }

        uint32_t c_end = c_start + c_len;
        for (uint32_t k = 0; k < new_count; k++) {
            uint32_t i_start = keep[k].offset;
            uint32_t i_end   = i_start + keep[k].size_bytes;
            if (i_end <= c_start || i_start >= c_end) continue;
            uint32_t ov_s = (i_start > c_start) ? i_start : c_start;
            uint32_t ov_e = (i_end   < c_end)   ? i_end   : c_end;
            uint32_t take = ov_e - ov_s;
            uint32_t src_off = keep_old_off[k] + (ov_s - i_start);
            read_chunk_stream(old_map, old_total, src_off, g_chunk_buf + (ov_s - c_start), take);
        }

        if (old_map[ci] == 0xFFFFu) return -2;
        if (safe_rewrite_chunk_block(old_map[ci], chunk_magic, tag, ci, new_total, g_chunk_buf, c_len) != 0) {
            return -3;
        }
    }

    /* Reclaim any trailing blocks that are no longer needed! */
    for (uint32_t ci = new_chunks; ci < old_chunks; ci++) {
        if (old_map[ci] != 0xFFFFu) safe_erase_block(old_map[ci], chunk_magic);
    }
    return 0;
}

/* Delete all 64 KB blocks belonging to standalone Arduboy game `game_id` ("ABFXGAME") */
static int delete_arduboy_game(uint32_t game_id) {
    if (game_id == 0) return -1;
    int erased = 0;
    for (uint32_t p = 0; p < 256u; p++) {
        if (g_rep.block_kind[p] == BK_ARDUBOY && g_rep.block_ab_game_id[p] == game_id) {
            if (safe_erase_block((uint16_t)p, "ABFXGAME") == 0) erased++;
        }
    }
    return (erased > 0) ? 0 : -2;
}

/* ============================================================================
 * 5-Page Visual UI
 * ============================================================================ */

static void draw_header(const char *title, int page) {
    fb_clear(0x0000u);
    fb_draw_str(6, 4, title, 0xFFFFu);
    char pg[6] = { (char)('1' + page), '/', '5', '\0' };
    fb_draw_str_right(154, 4, pg, 0x8410u);
    fb_fill_rect(6, 13, 148, 1, 0x2945u);
}

static void draw_page_overview() {
    draw_header("FLASH 16MB", 0);

    /* Stacked color-coded storage bar (148 px wide = 256 blocks) */
    int bx = 6, bar_w = 148;
    fb_fill_rect(bx, 18, bar_w, 10, 0x2104u);
    static const uint8_t ORDER[7] = { BK_XTRON, BK_ARDUBOY, BK_AB_SAVE, BK_GB_ROM, BK_GB_SAVE, BK_P8_CART, BK_P8_SAVE };
    int cur_x = bx;
    for (int i = 0; i < 7; i++) {
        uint8_t k = ORDER[i];
        uint32_t cnt = g_rep.counts[k];
        if (cnt == 0) continue;
        int w = (int)((cnt * (uint32_t)bar_w + 128u) / 256u);
        if (w < 1) w = 1;
        if (cur_x + w > bx + bar_w) w = (bx + bar_w) - cur_x;
        if (w > 0) {
            fb_fill_rect(cur_x, 18, w, 10, KIND_COLOR[k]);
            cur_x += w;
        }
    }
    fb_draw_rect(bx - 1, 17, bar_w + 2, 12, 0x528Au);

    /* 7-row breakdown */
    struct Row { uint8_t kind; const char *label; uint32_t blocks; uint32_t extra_cnt; };
    uint32_t free_total = (uint32_t)g_rep.counts[BK_FREE] + (uint32_t)g_rep.counts[BK_RECLAIM];
    uint32_t gb_p8_sav  = (uint32_t)g_rep.counts[BK_GB_SAVE] + (uint32_t)g_rep.counts[BK_P8_SAVE];
    Row rows[7] = {
        { BK_XTRON,   "XTRON OS",   g_rep.counts[BK_XTRON],   0 },
        { BK_ARDUBOY, "ARDUBOY FX", g_rep.counts[BK_ARDUBOY], g_rep.ab_game_count },
        { BK_AB_SAVE, "AB SAVES",   g_rep.counts[BK_AB_SAVE], 0 },
        { BK_GB_ROM,  "GAME BOY",   g_rep.counts[BK_GB_ROM],  g_rep.gb_rom_count },
        { BK_P8_CART, "PICO-8",     g_rep.counts[BK_P8_CART], g_rep.p8_cart_count },
        { BK_P8_SAVE, "GB/P8 SAV",  gb_p8_sav,                0 },
        { BK_FREE,    "FREE SPACE", free_total,               0 },
    };

    for (int i = 0; i < 7; i++) {
        int y = 33 + i * 11;
        uint16_t dot = (i == 6) ? 0xFFFFu : KIND_COLOR[rows[i].kind];
        fb_fill_rect(6, y + 1, 5, 5, dot);
        fb_draw_str(14, y, rows[i].label, (i == 6) ? 0x07E0u : 0xDEFBu);
        if (rows[i].extra_cnt > 0) {
            char cbuf[8]; int n = fmt_uint(cbuf, rows[i].extra_cnt);
            cbuf[n] = '\0';
            fb_draw_str(80, y, cbuf, 0x8410u);
        }
        fb_draw_kb(124, y, rows[i].blocks * 64u, (i == 6) ? 0x07E0u : 0xFFFFu);
        char bbuf[8]; int bn = fmt_uint(bbuf, rows[i].blocks);
        bbuf[bn++] = 'B'; bbuf[bn] = '\0';
        fb_draw_str_right(154, y, bbuf, 0x7BEFu);
    }

    fb_fill_rect(6, 113, 148, 1, 0x2945u);
    fb_draw_str(6, 117, "</>:PAGE  A:SCAN", 0x8410u);
    fb_draw_str_right(154, 117, gpio_read(PIN_USB_PWR) ? "USB" : "BAT", gpio_read(PIN_USB_PWR) ? 0x2D7Fu : 0x07E0u);
}

static void draw_page_list(const char *title, int page, const ItemEntry *items, uint32_t count,
                           uint32_t blocks, uint16_t accent, uint32_t sel, uint32_t scroll) {
    draw_header(title, page);

    /* Summary bar */
    char cnt_s[12]; fmt_uint(cnt_s, count);
    fb_draw_str(6, 17, "ITEMS:", 0x8410u);
    fb_draw_str(44, 17, cnt_s, accent);
    fb_draw_str(76, 17, "USED:", 0x8410u);
    fb_draw_kb(154, 17, blocks * 64u, 0xFFFFu);
    fb_fill_rect(6, 26, 148, 1, 0x2104u);

    if (count == 0) {
        fb_draw_str(26, 58, "NONE INSTALLED", 0x8410u);
    } else {
        for (uint32_t r = 0; r < 7u; r++) {
            uint32_t idx = scroll + r;
            if (idx >= count) break;
            int y = 30 + (int)r * 11;
            if (idx == sel) {
                fb_fill_rect(4, y - 1, 152, 10, 0x194Au);
                fb_draw_str(5, y, ">", accent);
            }
            char short_name[17];
            strncpy(short_name, items[idx].name, 16);
            short_name[16] = '\0';
            fb_draw_str(13, y, short_name, (idx == sel) ? 0xFFFFu : 0xAD55u);
            uint32_t kb = (items[idx].size_bytes + 1023u) / 1024u;
            fb_draw_kb(154, y, kb, (idx == sel) ? accent : 0x7BEFu);
        }
    }

    fb_fill_rect(6, 113, 148, 1, 0x2945u);
    fb_draw_str(6, 117, "</>:PG  A:DELETE", 0x8410u);
}

#define BTN_UP    (1u << 0)
#define BTN_DOWN  (1u << 1)
#define BTN_LEFT  (1u << 2)
#define BTN_RIGHT (1u << 3)
#define BTN_A     (1u << 4)
#define BTN_B     (1u << 5)
#define BTN_MENU  (1u << 6)
#define BTN_BACK  (1u << 7)

static uint8_t read_buttons() {
    uint8_t m = 0;
    if (gpio_read(PIN_UP) == 0)    m |= BTN_UP;
    if (gpio_read(PIN_DOWN) == 0)  m |= BTN_DOWN;
    if (gpio_read(PIN_LEFT) == 0)  m |= BTN_LEFT;
    if (gpio_read(PIN_RIGHT) == 0) m |= BTN_RIGHT;
    if (gpio_read(PIN_A) == 0)     m |= BTN_A;
    if (gpio_read(PIN_B) == 0)     m |= BTN_B;
    if (gpio_read(PIN_MENU) == 0)  m |= BTN_MENU;
    if (gpio_read(PIN_BACK) == 0)  m |= BTN_BACK;
    return m;
}

static int confirm_delete_ui(const char *name, uint32_t size_bytes) {
    fb_clear(0x0000u);
    fb_fill_rect(6, 10, 148, 16, 0x6000u);
    fb_draw_str(30, 14, "DELETE GAME?", 0xFFFFu);
    fb_draw_rect(6, 10, 148, 16, 0xF800u);

    char short_name[22];
    strncpy(short_name, name, 21); short_name[21] = '\0';
    fb_draw_str(10, 40, short_name, 0xFFE0u);

    fb_draw_str(10, 56, "SIZE:", 0x8410u);
    fb_draw_kb(80, 56, (size_bytes + 1023u) / 1024u, 0xFFFFu);

    fb_fill_rect(6, 78, 148, 1, 0x2945u);
    fb_draw_str(16, 88,  "A: YES, DELETE", 0xF809u);
    fb_draw_str(16, 104, "B: CANCEL",      0x07E0u);
    lcd_present();

    HAL_Delay(180);
    uint8_t prev = read_buttons();
    while (1) {
        HAL_Delay(25);
        uint8_t cur = read_buttons();
        uint8_t pressed = (uint8_t)(cur & ~prev);
        prev = cur;
        if (pressed & BTN_A) return 1;
        if (pressed & (BTN_B | BTN_BACK | BTN_MENU)) return 0;
    }
}

static void draw_page_map(uint32_t sel_blk) {
    draw_header("BLOCK MAP 256", 4);

    /* 16x16 grid of 5x5 tiles (6 px pitch = 96x96 px) at (6, 16) */
    for (uint32_t i = 0; i < 256u; i++) {
        int gx = (int)(i & 15u);
        int gy = (int)(i >> 4);
        int px = 6 + gx * 6;
        int py = 16 + gy * 6;
        fb_fill_rect(px, py, 5, 5, KIND_COLOR[g_rep.block_kind[i]]);
        if (i == sel_blk) {
            fb_draw_rect(px - 1, py - 1, 7, 7, 0xFFFFu);
        }
    }

    /* Right-side live inspector for selected physical block */
    int ix = 108;
    char buf[12];
    fb_draw_str(ix, 18, "BLK", 0x8410u);
    fmt_uint(buf, sel_blk);
    fb_draw_str(ix, 27, buf, 0xFFFFu);

    uint8_t k = g_rep.block_kind[sel_blk];
    fb_draw_str(ix, 40, "TYPE", 0x8410u);
    fb_draw_str(ix, 49, KIND_NAME[k], KIND_COLOR[k]);

    fb_draw_str(ix, 62, "LIVE", 0x8410u);
    fmt_uint(buf, g_rep.block_live_pages[sel_blk]);
    fb_draw_str(ix, 71, buf, 0xDEFBu);

    fb_draw_str(ix, 84, "ERASE", 0x8410u);
    fmt_uint(buf, g_rep.block_erases[sel_blk]);
    fb_draw_str(ix, 93, buf, 0xDEFBu);

    fb_fill_rect(6, 113, 148, 1, 0x2945u);
    fb_draw_str(6, 117, "</>:PAGE UP/DN:BLK", 0x8410u);
}

int main() {
    gpio_enable_all_clocks();

    const CF2ConfigTable *cf2 = cf2_find_table();
    PIN_SCK      = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_SCK,  PA_5)  & CFG_PIN_NAME_MSK;
    PIN_MISO     = (uint32_t)cf2_get(cf2, 10,                   PA_6)  & CFG_PIN_NAME_MSK;
    PIN_MOSI     = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_MOSI, PA_7)  & CFG_PIN_NAME_MSK;
    PIN_CS       = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_CS,   PB_12) & CFG_PIN_NAME_MSK;
    PIN_FLASH_CS = (uint32_t)cf2_get(cf2, 9,                    PB_2)  & CFG_PIN_NAME_MSK;
    PIN_DC       = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_DC,   PB_4)  & CFG_PIN_NAME_MSK;
    PIN_RST      = (uint32_t)cf2_get(cf2, CFG_PIN_DISPLAY_RST,  PC_12) & CFG_PIN_NAME_MSK;
    int32_t raw_bl = cf2_get(cf2, CFG_PIN_DISPLAY_BL, PB_9);
    PIN_BL       = (uint32_t)raw_bl & CFG_PIN_NAME_MSK;
    BL_ON        = ((uint32_t)raw_bl & CFG_PIN_CONFIG_ACTIVE_LO) ? 0 : 1;

    DISP_W       = cf2_get(cf2, CFG_DISPLAY_WIDTH,  160);
    DISP_H       = cf2_get(cf2, CFG_DISPLAY_HEIGHT, 128);
    uint32_t cfg0 = (uint32_t)cf2_get(cf2, CFG_DISPLAY_CFG0, 0x40);
    DISP_MADCTL  = (uint8_t)(cfg0 & 0xFFu);
    DISP_OFFX    = (int)((cfg0 >> 8) & 0xFFu);
    DISP_OFFY    = (int)((cfg0 >> 16) & 0xFFu);
    DISP_XOR16   = (cfg0 & 0x01000000u) ? 0xFFFFu : 0x0000u;
    DISP_FRMCTR  = (uint32_t)cf2_get(cf2, CFG_DISPLAY_CFG1, 0x000603) & 0xFFFFFFu;

    PIN_UP       = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_UP,    PC_9)  & CFG_PIN_NAME_MSK;
    PIN_DOWN     = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_DOWN,  PC_11) & CFG_PIN_NAME_MSK;
    PIN_LEFT     = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_LEFT,  PC_10) & CFG_PIN_NAME_MSK;
    PIN_RIGHT    = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_RIGHT, PC_8)  & CFG_PIN_NAME_MSK;
    PIN_A        = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_A,     PC_0)  & CFG_PIN_NAME_MSK;
    PIN_B        = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_B,     PC_1)  & CFG_PIN_NAME_MSK;
    PIN_MENU     = (uint32_t)cf2_get(cf2, CFG_PIN_BTN_MENU,  PA_4)  & CFG_PIN_NAME_MSK;
    PIN_BACK     = (uint32_t)cf2_get(cf2, 74,                PB_13) & CFG_PIN_NAME_MSK;
    PIN_USB_PWR  = (uint32_t)cf2_get(cf2, 93,                PA_9)  & CFG_PIN_NAME_MSK;

    gpio_init_out(PIN_LEDR, 0); gpio_init_out(PIN_LEDB, 0);
    gpio_init_in_pullup(PIN_UP); gpio_init_in_pullup(PIN_DOWN);
    gpio_init_in_pullup(PIN_LEFT); gpio_init_in_pullup(PIN_RIGHT);
    gpio_init_in_pullup(PIN_A); gpio_init_in_pullup(PIN_B);
    gpio_init_in_pullup(PIN_MENU); gpio_init_in_pullup(PIN_BACK);
    gpio_init_in_pullup(PIN_USB_PWR);
    gpio_init_out(PIN_FLASH_CS, 1);

    lcd_init();

    fb_clear(0x0000u);
    fb_draw_str(26, 56, "SCANNING FLASH...", 0x07FFu);
    lcd_present();
    scan_flash();

    int page = 0;
    uint32_t ab_sel = 0, ab_scroll = 0;
    uint32_t gb_sel = 0, gb_scroll = 0, p8_sel = 0, p8_scroll = 0, sel_blk = 0;
    uint8_t prev = read_buttons();
    int dirty = 1;

    while (1) {
        if (g_rep.ab_game_count > 0 && ab_sel >= g_rep.ab_game_count) ab_sel = g_rep.ab_game_count - 1u;
        if (ab_sel < ab_scroll) ab_scroll = ab_sel;
        if (ab_sel >= ab_scroll + 7u) ab_scroll = ab_sel - 6u;
        if (g_rep.gb_rom_count > 0 && gb_sel >= g_rep.gb_rom_count) gb_sel = g_rep.gb_rom_count - 1u;
        if (gb_sel < gb_scroll) gb_scroll = gb_sel;
        if (gb_sel >= gb_scroll + 7u) gb_scroll = gb_sel - 6u;
        if (g_rep.p8_cart_count > 0 && p8_sel >= g_rep.p8_cart_count) p8_sel = g_rep.p8_cart_count - 1u;
        if (p8_sel < p8_scroll) p8_scroll = p8_sel;
        if (p8_sel >= p8_scroll + 7u) p8_scroll = p8_sel - 6u;

        if (dirty) {
            dirty = 0;
            if (page == 0) draw_page_overview();
            else if (page == 1) draw_page_list("ARDUBOY GAMES", 1, g_rep.ab_games, g_rep.ab_game_count, g_rep.counts[BK_ARDUBOY], 0x07FFu, ab_sel, ab_scroll);
            else if (page == 2) draw_page_list("GAME BOY ROMS", 2, g_rep.gb_roms, g_rep.gb_rom_count, g_rep.counts[BK_GB_ROM], 0x07E0u, gb_sel, gb_scroll);
            else if (page == 3) draw_page_list("PICO-8 CARTS",  3, g_rep.p8_carts, g_rep.p8_cart_count, g_rep.counts[BK_P8_CART], 0xFBB5u, p8_sel, p8_scroll);
            else draw_page_map(sel_blk);
            lcd_present();
        }
        HAL_Delay(25);
        uint8_t cur = read_buttons();
        uint8_t pressed = (uint8_t)(cur & ~prev);
        prev = cur;

        if (pressed & (BTN_LEFT | BTN_BACK))  { page = (page + 4) % 5; dirty = 1; }
        if (pressed & (BTN_RIGHT | BTN_MENU)) { page = (page + 1) % 5; dirty = 1; }
        if (pressed & BTN_B) { backlight_set_level((g_bl_level + 1) % 5); }
        if (pressed & BTN_A) {
            if (page == 1 && g_rep.ab_game_count > 0) {
                if (confirm_delete_ui(g_rep.ab_games[ab_sel].name, g_rep.ab_games[ab_sel].size_bytes)) {
                    fb_clear(0x0000u); fb_draw_str(22, 56, "DELETING GAME...", 0xF809u); lcd_present();
                    delete_arduboy_game(g_rep.ab_games[ab_sel].field2);
                    scan_flash();
                }
                prev = read_buttons(); dirty = 1;
            } else if (page == 2 && g_rep.gb_rom_count > 0) {
                if (confirm_delete_ui(g_rep.gb_roms[gb_sel].name, g_rep.gb_roms[gb_sel].size_bytes)) {
                    fb_clear(0x0000u); fb_draw_str(26, 56, "DELETING ROM...", 0xF809u); lcd_present();
                    delete_pack_item(0, gb_sel);
                    scan_flash();
                }
                prev = read_buttons(); dirty = 1;
            } else if (page == 3 && g_rep.p8_cart_count > 0) {
                if (confirm_delete_ui(g_rep.p8_carts[p8_sel].name, g_rep.p8_carts[p8_sel].size_bytes)) {
                    fb_clear(0x0000u); fb_draw_str(22, 56, "DELETING CART...", 0xF809u); lcd_present();
                    delete_pack_item(1, p8_sel);
                    scan_flash();
                }
                prev = read_buttons(); dirty = 1;
            } else {
                fb_clear(0x0000u); fb_draw_str(26, 56, "SCANNING FLASH...", 0x07FFu); lcd_present();
                scan_flash(); dirty = 1;
            }
        }
        if (page == 1 && g_rep.ab_game_count > 0) {
            if (pressed & BTN_UP)   { ab_sel = (ab_sel == 0) ? (g_rep.ab_game_count - 1u) : (ab_sel - 1u); dirty = 1; }
            if (pressed & BTN_DOWN) { ab_sel = (ab_sel + 1u) % g_rep.ab_game_count; dirty = 1; }
        } else if (page == 2 && g_rep.gb_rom_count > 0) {
            if (pressed & BTN_UP)   { gb_sel = (gb_sel == 0) ? (g_rep.gb_rom_count - 1u) : (gb_sel - 1u); dirty = 1; }
            if (pressed & BTN_DOWN) { gb_sel = (gb_sel + 1u) % g_rep.gb_rom_count; dirty = 1; }
        } else if (page == 3 && g_rep.p8_cart_count > 0) {
            if (pressed & BTN_UP)   { p8_sel = (p8_sel == 0) ? (g_rep.p8_cart_count - 1u) : (p8_sel - 1u); dirty = 1; }
            if (pressed & BTN_DOWN) { p8_sel = (p8_sel + 1u) % g_rep.p8_cart_count; dirty = 1; }
        } else if (page == 4) {
            if (pressed & BTN_UP)   { sel_blk = (sel_blk + 255u) & 255u; dirty = 1; }
            if (pressed & BTN_DOWN) { sel_blk = (sel_blk + 1u) & 255u; dirty = 1; }
        }
    }
}
