#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stddef.h>
#include <stdint.h>

#define TELEMETRY_SYNC_0       0xAAU
#define TELEMETRY_SYNC_1       0x55U
#define TELEMETRY_MAX_CHANNELS 8U
#define TELEMETRY_FRAME_SIZE(count) (8U + (4U * (size_t)(count)))

/**
 * @brief Packs [0xAA, 0x55, count, t_ms(LE), values[0..count-1](LE), xor] into buf.
 * @return size_t packed frame length in bytes, or 0 on invalid arguments.
 */
size_t Telemetry_PackFrame(uint8_t* buf, size_t buf_cap,
                           uint32_t t_ms, const float* values, uint8_t count);

#endif /* TELEMETRY_H */