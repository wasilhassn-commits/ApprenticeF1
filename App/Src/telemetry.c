#include "telemetry.h"

#include <math.h>
#include <string.h>

static void pack_u32_le(uint8_t* dst, uint32_t val) {
    dst[0] = (uint8_t)(val & 0xFFU);
    dst[1] = (uint8_t)((val >> 8) & 0xFFU);
    dst[2] = (uint8_t)((val >> 16) & 0xFFU);
    dst[3] = (uint8_t)((val >> 24) & 0xFFU);
}

static void pack_f32_le(uint8_t* dst, float val) {
    uint32_t bits = 0U;
    memcpy(&bits, &val, sizeof(bits));
    pack_u32_le(dst, bits);
}

size_t Telemetry_PackFrame(uint8_t* buf, size_t buf_cap,
                           uint32_t t_ms, const float* values, uint8_t count) {
    if (!buf || !values || count == 0U || count > TELEMETRY_MAX_CHANNELS) {
        return 0U;
    }

    size_t frame_len = TELEMETRY_FRAME_SIZE(count);
    if (buf_cap < frame_len) {
        return 0U;
    }

    for (uint8_t i = 0U; i < count; ++i) {
        if (!isfinite(values[i])) {
            return 0U;
        }
    }

    buf[0] = TELEMETRY_SYNC_0;
    buf[1] = TELEMETRY_SYNC_1;
    buf[2] = count;
    pack_u32_le(&buf[3], t_ms);

    for (uint8_t i = 0U; i < count; ++i) {
        pack_f32_le(&buf[7U + (4U * (size_t)i)], values[i]);
    }

    uint8_t xsum = 0U;
    for (size_t i = 2U; i < frame_len - 1U; ++i) {
        xsum ^= buf[i];
    }
    buf[frame_len - 1U] = xsum;

    return frame_len;
}