#ifndef OWT_OLED_FONTS_H
#define OWT_OLED_FONTS_H

#include <stdint.h>

/* Classic 5x7 ASCII bitmap font (6x8 cell), covering 0x20 (' ') .. 0x7E ('~').
 * Column-major: bit0 = top row (y+0), bit6 = bottom row (y+6). */
extern const uint8_t g_owt_font5x7[95][5];

/* Return width in pixels of a giant 24px-tall cockpit glyph (0 if unsupported) */
uint8_t owt_big24_char_width(char ch);

#endif /* OWT_OLED_FONTS_H */
