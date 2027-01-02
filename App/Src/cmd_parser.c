#include "cmd_parser.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static Cmd_t parse_line(const char *line)
{
    static const struct { const char *name; CmdType_t type; float min, max; } table[] = {
        { "kp ",   CMD_KP,     0.0f,            1000.0f },
        { "ki ",   CMD_KI,     0.0f,            1000.0f },
        { "kd ",   CMD_KD,     0.0f,            1000.0f },
        { "t ",    CMD_TARGET, -CMD_TARGET_MAX, CMD_TARGET_MAX },
        { "rate ", CMD_RATE,   0.0f,            1000.0f },
    };
    const Cmd_t invalid = { CMD_INVALID, 0.0f };

    for (size_t i = 0; i < sizeof table / sizeof table[0]; i++) {
        const size_t n = strlen(table[i].name);
        if (strncmp(line, table[i].name, n) != 0) {
            continue;
        }
        char *end;
        const float v = strtof(line + n, &end);
        if (end == line + n || *end != '\0' || !isfinite(v) ||
            v < table[i].min || v > table[i].max) {
            return invalid;
        }
        return (Cmd_t){ table[i].type, v };
    }
    return invalid;
}

void CmdParser_Init(CmdParser_t *p)
{
    *p = (CmdParser_t){0};
}

bool CmdParser_Feed(CmdParser_t *p, char byte, Cmd_t *out)
{
    if (byte != '\n' && byte != '\r') {
        if (byte == '\0' || p->len >= CMD_LINE_MAX - 1) {
            p->bad = true;
        } else {
            p->buf[p->len++] = byte;
        }
        return false;
    }
    if (p->len == 0 && !p->bad) {
        return false; /* empty line, e.g. the '\n' of "\r\n" */
    }
    p->buf[p->len] = '\0';
    *out = p->bad ? (Cmd_t){ CMD_INVALID, 0.0f } : parse_line(p->buf);
    CmdParser_Init(p);
    return true;
}
