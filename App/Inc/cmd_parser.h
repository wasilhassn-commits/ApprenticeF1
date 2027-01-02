#pragma once
#include <stdbool.h>
#include <stddef.h>

#define CMD_LINE_MAX   32
#define CMD_TARGET_MAX 60.0f /* deg */

typedef enum { CMD_INVALID, CMD_KP, CMD_KI, CMD_KD, CMD_TARGET, CMD_RATE } CmdType_t;

typedef struct {
    CmdType_t type;
    float     value;
} Cmd_t;

typedef struct {
    char   buf[CMD_LINE_MAX];
    size_t len;
    bool   bad; /* line too long or contains NUL */
} CmdParser_t;

void CmdParser_Init(CmdParser_t *p);

/* Feed one byte. Returns true when a non-empty line ends; check out->type. */
bool CmdParser_Feed(CmdParser_t *p, char byte, Cmd_t *out);
