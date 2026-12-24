#ifndef OWT_APP_OLED_UI_H
#define OWT_APP_OLED_UI_H

#include "app_context.h"

#define OWT_OLED_PAGE_COUNT 5U

void app_oled_show_splash(uint8_t hw_ver_bits);
void app_oled_render(const owt_app_t *app);

#endif /* OWT_APP_OLED_UI_H */
