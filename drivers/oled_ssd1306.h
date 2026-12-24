#ifndef OWT_OLED_SSD1306_H
#define OWT_OLED_SSD1306_H

#include <stdint.h>
#include <stdbool.h>

#define OWT_OLED_W 128U
#define OWT_OLED_H 64U

void oled_init(void);
void oled_clear(void);
void oled_pixel(int16_t x, int16_t y, bool on);
void oled_hline(int16_t x, int16_t y, int16_t w, bool on);
void oled_vline(int16_t x, int16_t y, int16_t h, bool on);
void oled_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void oled_fill_rect(int16_t x, int16_t y, int16_t w, int16_t h, bool on);
void oled_invert_rect(int16_t x, int16_t y, int16_t w, int16_t h);
void oled_draw_bar(int16_t x, int16_t y, int16_t w, int16_t h, uint8_t pct);

void oled_draw_str6x8(int16_t x, int16_t y, const char *s, bool invert);
void oled_draw_str12x16(int16_t x, int16_t y, const char *s, bool invert);
int16_t oled_draw_big24(int16_t x, int16_t y, const char *s);
int16_t oled_measure_big24(const char *s);

/* Mark framebuffer ready to flush; oled_flush_step() transfers 1 page (128B, ~140us) per call */
void oled_commit(void);
void oled_flush_step(void);
void oled_flush_all_blocking(void);

#endif /* OWT_OLED_SSD1306_H */
