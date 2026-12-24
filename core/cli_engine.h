#ifndef OWT_CLI_ENGINE_H
#define OWT_CLI_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define OWT_CLI_LINE_MAX  128U
#define OWT_CLI_MAX_ARGS  8U

typedef void (*owt_cli_write_fn)(const char *str, size_t len, void *ctx);
typedef int  (*owt_cli_handler_fn)(int argc, char **argv, owt_cli_write_fn write_fn, void *write_ctx, void *user_ctx);

typedef struct {
    const char *name;
    const char *help;
    owt_cli_handler_fn handler;
} owt_cli_cmd_t;

typedef struct {
    char line[OWT_CLI_LINE_MAX];
    size_t pos;
    bool echo;
    const owt_cli_cmd_t *cmds;
    size_t cmd_count;
    owt_cli_write_fn write_fn;
    void *write_ctx;
    void *user_ctx;
    uint32_t cmds_executed;
} owt_cli_t;

void owt_cli_init(owt_cli_t *cli, const owt_cli_cmd_t *cmds, size_t cmd_count,
                  owt_cli_write_fn write_fn, void *write_ctx, void *user_ctx);
void owt_cli_feed_char(owt_cli_t *cli, char ch);
int  owt_cli_exec_line(owt_cli_t *cli, char *mutable_line);
void owt_cli_printf(owt_cli_write_fn write_fn, void *write_ctx, const char *fmt, ...);

#endif /* OWT_CLI_ENGINE_H */
