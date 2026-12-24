#include "oled_ssd1306.h"
#include "oled_fonts.h"
#include "bsp_oled_spi.h"
#include <string.h>

/* Front/back 1 KB SSD1306 page buffers (page 0..7 x 128 columns) */
static uint8_t g_fb_draw[8][128];
static uint8_t g_fb_tx[8][128];
static uint8_t g_dirty_mask = 0xFFU;
static uint8_t g_next_page  = 0U;

void oled_init(void) {
    bsp_oled_spi_init();
    bsp_oled_reset_pulse();

    /* Verified C63A HW_1_1 SSD1306 initialization sequence (matches bsp_oled.c) */
    static const uint8_t init_cmds[] = {
        0xAE,       /* Display OFF */
        0xD5, 0x80, /* Clock divide ratio / osc freq */
        0xA8, 0x3F, /* Multiplex 1/64 */
        0xD3, 0x00, /* Display offset = 0 */
        0x40,       /* Start line = 0 */
        0x8D, 0x14, /* Charge pump ON */
        0x20, 0x02, /* Page addressing mode */
        0xA1,       /* Segment remap 0->127 */
        0xC0,       /* COM scan normal (requires page=7-y/8, bit=7-y%8) */
        0xDA, 0x12, /* COM pins hardware config */
        0x81, 0xEF, /* High contrast (crisp daylight visibility) */
        0xD9, 0xF1, /* Pre-charge period */
        0xDB, 0x30, /* VCOMH deselect */
        0xA4,       /* Resume RAM display */
        0xA6,       /* Normal display (non-inverted) */
        0xAF        /* Display ON */
    };
    for (size_t i = 0U; i < sizeof(init_cmds); i++) {
        bsp_oled_write_cmd(init_cmds[i]);
    }

    oled_clear();
    oled_commit();
    oled_flush_all_blocking();
}

void oled_clear(void) {
    memset(g_fb_draw, 0, sizeof(g_fb_draw));
}

void oled_pixel(int16_t x, int16_t y, bool on) {
    if (x < 0 || x >= (int16_t)OWT_OLED_W || y < 0 || y >= (int16_t)OWT_OLED_H) return;
    /* Exact C63A physical mapping (COM scan 0xC0 flips vertical page/bit order) */
    uint8_t page = (uint8_t)(7U - ((uint8_t)y >> 3U));
    uint8_t mask = (uint8_t)(1U << (7U - ((uint8_t)y & 7U)));
    if (on) {
        g_fb_draw[page][x] |= mask;
    } else {
        g_fb_draw[page][x] &= (uint8_t)(~mask);
    }
}

void oled_hline(int16_t x, int16_t y, int16_t w, bool on) {
    for (int16_t i = 0; i < w; i++) {
        oled_pixel(x + i, y, on);
    }
}

void oled_vline(int16_t x, int16_t y, int16_t h, bool on) {
    for (int16_t i = 0; i < h; i++) {
        oled_pixel(x, y + i, on);
    }
}

void oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    if (w <= 0 || h <= 0) return;
    oled_hline(x, y, w, on);
    oled_hline(x, y + h - 1, w, on);
    oled_vline(x, y, h, on);
    oled_vline(x + w - 1, y, h, on);
}

void oled_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on) {
    for (int16_t yy = y; yy < y + h; yy++) {
        for (int16_t xx = x; xx < x + w; xx++) {
            oled_pixel(xx, yy, on);
        }
    }
}

void oled_invert_rect(int16_t x, int16_t y, int16_t w, int16_t h) {
    for (int16_t yy = y; yy < y + h; yy++) {
        if (yy < 0 || yy >= (int16_t)OWT_OLED_H) continue;
        uint8_t page = (uint8_t)(7U - ((uint8_t)yy >> 3U));
        uint8_t mask = (uint8_t)(1U << (7U - ((uint8_t)yy & 7U)));
        for (int16_t xx = x; xx < x + w; xx++) {
            if (xx < 0 || xx >= (int16_t)OWT_OLED_W) continue;
            g_fb_draw[page][xx] ^= mask;
        }
    }
}

void oled_draw_bar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t pct) {
    if (pct > 100U) pct = 100U;
    oled_rect(x, y, w, h, true);
    int16_t inner_w = w - 4;
    int16_t inner_h = h - 4;
    if (inner_w > 0 && inner_h > 0) {
        oled_fill_rect(x + 2, y + 2, inner_w, inner_h, false);
        int16_t fill_w = (int16_t)(((int32_t)inner_w * pct) / 100);
        if (fill_w > 0) {
            oled_fill_rect(x + 2, y + 2, fill_w, inner_h, true);
        }
    }
}

static void draw_char_scaled(int16_t x, int16_t y, char ch, uint8_t scale, bool invert) {
    uint8_t idx = (ch >= 0x20 && ch <= 0x7E) ? (uint8_t)(ch - 0x20) : 0U;
    const uint8_t *col = g_owt_font5x7[idx];

    for (uint8_t c = 0U; c < 6U; c++) {
        uint8_t bits = (c < 5U) ? col[c] : 0U;
        for (uint8_t r = 0U; r < 8U; r++) {
            bool on = ((bits & (1U << r)) != 0U);
            if (invert) on = !on;
            if (scale == 1U) {
                oled_pixel(x + c, y + r, on);
            } else {
                oled_fill_rect(x + (int16_t)(c * scale),
                               y + (int16_t)(r * scale),
                               scale, scale, on);
            }
        }
    }
}

void oled_draw_str6x8(int16_t x, int16_t y, const char *s, bool invert) {
    if (!s) return;
    while (*s != '\0') {
        draw_char_scaled(x, y, *s++, 1U, invert);
        x += 6;
    }
}

void oled_draw_str12x16(int16_t x, int16_t y, const char *s, bool invert) {
    if (!s) return;
    while (*s != '\0') {
        draw_char_scaled(x, y, *s++, 2U, invert);
        x += 12;
    }
}

/* Crisp 14x24 geometric industrial 7-segment renderer (3px thick chamfered bars)
 * Segment bitmask:
 *   bit0=A(top), bit1=B(top-R), bit2=C(bot-R), bit3=D(bot),
 *   bit4=E(bot-L), bit5=F(top-L), bit6=G(mid) */
static void draw_hseg(int16_t x, int16_t y, int16_t len) {
    oled_hline(x + 1, y,     len - 2, true);
    oled_hline(x,     y + 1, len,     true);
    oled_hline(x + 1, y + 2, len - 2, true);
}

static void draw_vseg(int16_t x, int16_t y, int16_t len) {
    oled_vline(x,     y + 1, len - 2, true);
    oled_vline(x + 1, y,     len,     true);
    oled_vline(x + 2, y + 1, len - 2, true);
}

static uint8_t draw_big24_glyph(int16_t x, int16_t y, char ch) {
    static const uint8_t seg_lut[10] = {
        0x3FU, /* 0: A B C D E F */
        0x06U, /* 1: B C */
        0x5BU, /* 2: A B D E G */
        0x4FU, /* 3: A B C D G */
        0x66U, /* 4: B C F G */
        0x6DU, /* 5: A C D F G */
        0x7DU, /* 6: A C D E F G */
        0x07U, /* 7: A B C */
        0x7FU, /* 8: all */
        0x6FU  /* 9: A B C D F G */
    };

    if (ch >= '0' && ch <= '9') {
        uint8_t m = seg_lut[ch - '0'];
        /* 14 wide x 24 tall, crisp 1px segment bevel gap */
        if (m & (1U << 0)) draw_hseg(x + 2,  y + 0,  10); /* A */
        if (m & (1U << 1)) draw_vseg(x + 11, y + 2,  9);  /* B */
        if (m & (1U << 2)) draw_vseg(x + 11, y + 13, 9);  /* C */
        if (m & (1U << 3)) draw_hseg(x + 2,  y + 21, 10); /* D */
        if (m & (1U << 4)) draw_vseg(x + 0,  y + 13, 9);  /* E */
        if (m & (1U << 5)) draw_vseg(x + 0,  y + 2,  9);  /* F */
        if (m & (1U << 6)) draw_hseg(x + 2,  y + 10, 10); /* G */
        return 14U;
    }

    switch (ch) {
        case '.':
            oled_fill_rect(x + 1, y + 19, 3, 4, true);
            return 5U;
        case '-':
            draw_hseg(x + 1, y + 10, 8);
            return 10U;
        case '+':
            draw_hseg(x + 1, y + 10, 8);
            draw_vseg(x + 4, y + 7,  9);
            return 10U;
        case ' ':
            return 6U;
        case '%':
            /* Crisp geometric percent */
            oled_rect(x + 1, y + 3,  4, 4, true);
            oled_rect(x + 9, y + 17, 4, 4, true);
            for (int16_t i = 0; i < 16; i++) {
                int16_t dx = x + 11 - (i * 9) / 15;
                oled_pixel(dx,     y + 4 + i, true);
                oled_pixel(dx + 1, y + 4 + i, true);
            }
            return 14U;
        case 'V':
            /* Sleek tall unit V aligned to bottom of 24px row */
            draw_char_scaled(x + 1, y + 8, 'V', 2U, false);
            return 12U;
        case 'W':
            draw_char_scaled(x + 1, y + 8, 'W', 2U, false);
            return 13U;
        case 'A':
            draw_char_scaled(x + 1, y + 8, 'A', 2U, false);
            return 12U;
        default:
            draw_char_scaled(x, y + 8, ch, 2U, false);
            return 12U;
    }
}

int16_t oled_measure_big24(const char *s) {
    if (!s || *s == '\0') return 0;
    int16_t w = 0;
    while (*s != '\0') {
        w += (int16_t)owt_big24_char_width(*s);
        s++;
        if (*s != '\0') w += 2;
    }
    return w;
}

int16_t oled_draw_big24(int16_t x, int16_t y, const char *s) {
    if (!s) return x;
    while (*s != '\0') {
        uint8_t adv = draw_big24_glyph(x, y, *s);
        x += (int16_t)adv + 2;
        s++;
    }
    return x;
}

void oled_commit(void) {
    for (uint8_t p = 0U; p < 8U; p++) {
        if (memcmp(g_fb_tx[p], g_fb_draw[p], 128U) != 0) {
            memcpy(g_fb_tx[p], g_fb_draw[p], 128U);
            g_dirty_mask |= (uint8_t)(1U << p);
        }
    }
}

static void flush_one_page(uint8_t p) {
    bsp_oled_write_cmd((uint8_t)(0xB0U + p));
    bsp_oled_write_cmd(0x00U);
    bsp_oled_write_cmd(0x10U);
    bsp_oled_write_data_burst(g_fb_tx[p], 128U);
    g_dirty_mask &= (uint8_t)(~(1U << p));
}

void oled_flush_step(void) {
    if (g_dirty_mask == 0U) return;
    for (uint8_t tries = 0U; tries < 8U; tries++) {
        uint8_t p = g_next_page;
        g_next_page = (uint8_t)((g_next_page + 1U) & 7U);
        if ((g_dirty_mask & (1U << p)) != 0U) {
            flush_one_page(p);
            return;
        }
    }
}

void oled_flush_all_blocking(void) {
    for (uint8_t p = 0U; p < 8U; p++) {
        flush_one_page(p);
    }
}
