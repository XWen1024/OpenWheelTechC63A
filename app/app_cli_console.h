#ifndef OWT_APP_CLI_CONSOLE_H
#define OWT_APP_CLI_CONSOLE_H

#include "app_context.h"

void app_cli_init(owt_app_t *app);
void app_cli_poll(owt_app_t *app);
void app_cli_print_banner(const owt_app_t *app);

#endif /* OWT_APP_CLI_CONSOLE_H */
