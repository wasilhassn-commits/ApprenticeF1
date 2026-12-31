#include "telemetry.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static int s_tests_run = 0;
static int s_failures  = 0;

#define CHECK(cond)                                                               \
    do {                                                                          \
        if (!(cond)) {                                                            \
            fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);       \
            s_failures++;                                                         \
            return;                                                               \
        }                                                                         \
    } while (0)

#define RUN_TEST(fn)                                                              \
    do {                                                                          \
        s_tests_run++;                                                            \
        fn();                                                                     \
    } while (0)

static void test_pack_valid_frame(void) {
    const float vals[3] = { 45.0f, -60.5f, 12.25f };
    uint8_t buf[TELEMETRY_FRAME_SIZE(3)];

    size_t len = Telemetry_PackFrame(buf, sizeof(buf), 0x12345678U, vals, 3U);
    CHECK(len == TELEMETRY_FRAME_SIZE(3));
    CHECK(len == 20U);

    CHECK(buf[0] == TELEMETRY_SYNC_0);
    CHECK(buf[1] == TELEMETRY_SYNC_1);
    CHECK(buf[2] == 3U);

    /* Little-endian timestamp */
    CHECK(buf[3] == 0x78U);
    CHECK(buf[4] == 0x56U);
    CHECK(buf[5] == 0x34U);
    CHECK(buf[6] == 0x12U);

    /* Round-trip floats via memcpy */
    for (size_t i = 0U; i < 3U; ++i) {
        float decoded = 0.0f;
        memcpy(&decoded, &buf[7U + (4U * i)], sizeof(decoded));
        CHECK(fabsf(decoded - vals[i]) < 1e-6f);
    }

    /* XOR across payload bytes 2..18 */
    uint8_t xsum = 0U;
    for (size_t i = 2U; i < len - 1U; ++i) {
        xsum ^= buf[i];
    }
    CHECK(buf[len - 1U] == xsum);
}

static void test_pack_rejects_bad_args(void) {
    const float vals[2] = { 1.0f, 2.0f };
    uint8_t buf[TELEMETRY_FRAME_SIZE(TELEMETRY_MAX_CHANNELS)];

    CHECK(Telemetry_PackFrame(NULL, sizeof(buf), 0U, vals, 2U) == 0U);
    CHECK(Telemetry_PackFrame(buf, sizeof(buf), 0U, NULL, 2U) == 0U);
    CHECK(Telemetry_PackFrame(buf, sizeof(buf), 0U, vals, 0U) == 0U);
    CHECK(Telemetry_PackFrame(buf, sizeof(buf), 0U, vals, TELEMETRY_MAX_CHANNELS + 1U) == 0U);
    CHECK(Telemetry_PackFrame(buf, TELEMETRY_FRAME_SIZE(2) - 1U, 0U, vals, 2U) == 0U);

    const float bad_nan[2] = { 1.0f, NAN };
    const float bad_inf[2] = { INFINITY, 2.0f };
    CHECK(Telemetry_PackFrame(buf, sizeof(buf), 0U, bad_nan, 2U) == 0U);
    CHECK(Telemetry_PackFrame(buf, sizeof(buf), 0U, bad_inf, 2U) == 0U);
}

int main(void) {
    RUN_TEST(test_pack_valid_frame);
    RUN_TEST(test_pack_rejects_bad_args);

    if (s_failures != 0) {
        fprintf(stderr, "%d failure(s) across %d test(s)\n", s_failures, s_tests_run);
        return 1;
    }
    printf("OK (%d test groups passed)\n", s_tests_run);
    return 0;
}