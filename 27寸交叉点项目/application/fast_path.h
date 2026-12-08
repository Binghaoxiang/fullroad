#ifndef FAST_PATH_H
#define FAST_PATH_H
#include <stdint.h>

#define FAST_WAVE_MAGIC 0xD3u
#define FAST_WAVE_VALUES 24u
#define FAST_SCAN_ROI 1u
#define FAST_SCAN_SEARCH 2u
#define FAST_SCAN_FULL 4u
#define FAST_SCAN_LONG 8u
typedef struct {
    uint64_t sampled;
    uint8_t center, half, tracked, cursor, long_window;
    uint8_t scanned, flags, cycles;
    uint8_t misses; /* bounded ROI grace, never a replayed optical sample */
} FastScan;

uint64_t fast_scan_plan(FastScan *s, uint8_t n, uint8_t full);
void fast_scan_process(FastScan *s, uint16_t *v, uint8_t n);
uint8_t fast_wave_encode(const uint16_t *v, uint8_t n, uint16_t seq,
                         uint8_t fragment, uint8_t flags, uint8_t scanned,
                         uint8_t out[64]);
/* Validate completely before touching dst. Return 0 for malformed/stale data. */
uint8_t fast_wave_decode(const uint8_t *in, uint8_t len, uint16_t seq,
                         uint8_t n, uint8_t fragment, uint16_t *dst);
#endif
