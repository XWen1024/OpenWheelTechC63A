#include "cli_engine.h"
#include <string.h>
#include <stdio.h>
#include <stdarg.h>

void owt_cli_printf(owt_cli_write_fn write_fn, void *write_ctx, const char *fmt, ...) {
    if (!write_fn || !fmt) return;
    char buf[256];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    if (n > 0) {
        size_t len = ((size_t)n >= sizeof(buf)) ? (sizeof(buf) - 1U) : (size_t)n;
        write_fn(buf, len, write_ctx);
    }
}

void owt_cli_init(owt_cli_t *cli, const owt_cli_cmd_t *cmds, size_t cmd_count,
                  owt_cli_write_fn write_fn, void *write_ctx, void *user_ctx) {
    memset(cli, 0, sizeof(*cli));
    cli->cmds = cmds;
    cli->cmd_count = cmd_count;
    cli->write_fn = write_fn;
    cli->write_ctx = write_ctx;
    cli->user_ctx = user_ctx;
    cli->echo = false;
}

int owt_cli_exec_line(owt_cli_t *cli, char *mutable_line) {
    if (!cli || !mutable_line) return -1;

    char *argv[OWT_CLI_MAX_ARGS];
    int argc = 0;
    char *p = mutable_line;

    while (*p != '\0' && argc < (int)OWT_CLI_MAX_ARGS) {
        while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') p++;
        if (*p == '\0') break;
        argv[argc++] = p;
        while (*p != '\0' && *p != ' ' && *p != '\t' && *p != '\r' && *p != '\n') p++;
        if (*p != '\0') *p++ = '\0';
    }

    if (argc == 0) return 0;

    if (strcmp(argv[0], "help") == 0 || strcmp(argv[0], "?") == 0) {
        owt_cli_printf(cli->write_fn, cli->write_ctx, "OpenWheelTechC63A CLI Commands:\r\n");
        for (size_t i = 0; i < cli->cmd_count; i++) {
            owt_cli_printf(cli->write_fn, cli->write_ctx, "  %-12s %s\r\n",
                           cli->cmds[i].name, cli->cmds[i].help);
        }
        return 0;
    }

    for (size_t i = 0; i < cli->cmd_count; i++) {
        if (strcmp(argv[0], cli->cmds[i].name) == 0 && cli->cmds[i].handler) {
            cli->cmds_executed++;
            return cli->cmds[i].handler(argc, argv, cli->write_fn, cli->write_ctx, cli->user_ctx);
        }
    }

    owt_cli_printf(cli->write_fn, cli->write_ctx, "ERR: unknown command '%s' (type 'help')\r\n", argv[0]);
    return -1;
}

void owt_cli_feed_char(owt_cli_t *cli, char ch) {
    if (!cli) return;

    if (ch == '\r' || ch == '\n') {
        if (cli->pos > 0U) {
            cli->line[cli->pos] = '\0';
            if (cli->echo) owt_cli_printf(cli->write_fn, cli->write_ctx, "\r\n");
            (void)owt_cli_exec_line(cli, cli->line);
            cli->pos = 0U;
            if (cli->echo) owt_cli_printf(cli->write_fn, cli->write_ctx, "owt> ");
        }
        return;
    }

    if (ch == '\b' || ch == 0x7F) {
        if (cli->pos > 0U) {
            cli->pos--;
            if (cli->echo) owt_cli_printf(cli->write_fn, cli->write_ctx, "\b \b");
        }
        return;
    }

    if ((unsigned char)ch >= 0x20U && (unsigned char)ch < 0x7FU) {
        if (cli->pos + 1U < OWT_CLI_LINE_MAX) {
            cli->line[cli->pos++] = ch;
            if (cli->echo && cli->write_fn) {
                cli->write_fn(&ch, 1U, cli->write_ctx);
            }
        }
    }
}
