#undef NDEBUG
#include <assert.h>
#include <stdio.h>

#include "cmd_parser.h"

/* Feeds a string; returns how many lines completed. */
static int feed(CmdParser_t *p, const char *s, Cmd_t *out)
{
    int lines = 0;
    while (*s != '\0') {
        lines += CmdParser_Feed(p, *s++, out);
    }
    return lines;
}

static void expect(const char *line, CmdType_t type, float value)
{
    CmdParser_t p;
    Cmd_t c;
    CmdParser_Init(&p);
    assert(feed(&p, line, &c) == 1);
    assert(c.type == type && c.value == value);
}

int main(void)
{
    expect("kp 0.5\n", CMD_KP, 0.5f);
    expect("ki 2\n", CMD_KI, 2.0f);
    expect("kd 0.25\r\n", CMD_KD, 0.25f);
    expect("t -45\n", CMD_TARGET, -45.0f);
    expect("rate 0\n", CMD_RATE, 0.0f);

    const char *bad[] = { "kp\n", "kp \n", "kp abc\n", "kp 1x\n", "kp -1\n",
                          "kp nan\n", "t inf\n", "t 90\n", "rate -5\n", "foo 1\n",
                          "kp 1.0000000000000000000000000000000000\n" };
    for (size_t i = 0; i < sizeof bad / sizeof bad[0]; i++) {
        expect(bad[i], CMD_INVALID, 0.0f);
    }

    CmdParser_t p;
    Cmd_t c;
    CmdParser_Init(&p);
    assert(feed(&p, "k", &c) == 0); /* line split across two reads */
    assert(feed(&p, "p 3\n", &c) == 1 && c.type == CMD_KP && c.value == 3.0f);
    assert(feed(&p, "\r\n\n", &c) == 0);
    assert(feed(&p, "t 10\nt 20\n", &c) == 2 && c.value == 20.0f);

    puts("test_cmd_parser: all passed");
    return 0;
}
