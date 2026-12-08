// centroid.c
#include "centroid.h"
#include "config.h"
#include "runtime_params.h"
#include "bsp_uart.h"
#include <math.h>

#define ADC_MAX  4095.0f

#if CENTROID_ALGO_PEAK

/* Region moment, after the master has confirmed ONE spatial lobe.
 * Fourth-power normalized amplitude suppresses noisy wings continuously.
 * No argmax-centred
 * window, discrete width mode or history-dependent spatial anchor is used:
 * two similar local peaks can exchange height without moving the window.
 * Time filtering remains a separate step, in sensor coordinates. */
static void find_centroid(uint16_t *signal, uint16_t len, Centroid *c, uint8_t edge)
{
    (void)edge;
    uint16_t n = len > EDGE_SCRATCH_CAPACITY ? EDGE_SCRATCH_CAPACITY : len;
    uint16_t peak = 0;
    uint16_t support = 0;
    for (uint16_t i = 0; i < n; i++) {
        uint16_t value = signal[i] > 4095u ? 4095u : signal[i];
        if (value > peak) peak = value;
        if (value) support++;
    }
    c->peak = (float)peak / ADC_MAX;
    c->valid = support >= 2u && peak > 0u &&
               c->peak >= runtime_params_get()->centroid_threshold;
    c->position = 0.0f;
    if (!c->valid) { c->peak = 0.0f; return; }
    float sw = 0.0f, sx = 0.0f;
    float inv_peak = 1.0f/(float)peak;
    for (uint16_t i = 0; i < n; i++) {
        float value = (float)(signal[i] > 4095u ? 4095u : signal[i])*inv_peak;
        float square = value*value;
        float w = square*square;
        sw += w; sx += w*(float)i;
    }
    c->position = sx/sw;
}

void centroids_find(uint16_t *raw[8], const uint16_t *edge_len, Centroids *c)
{
    Centroid *out[8] = {
        &c->up, &c->down, &c->left, &c->right,
        &c->in_up, &c->in_down, &c->in_left, &c->in_right
    };
    for (uint8_t e = 0; e < 8; e++)
        find_centroid(raw[e], edge_len[e], out[e], e);
}

#else

/* 旧算法：绝对阈值 + 最大能量区域 + 加权平均（保留可回退） */
static void find_centroid(uint16_t *signal, uint16_t len, Centroid *c)
{
    float norm[EDGE_SCRATCH_CAPACITY];
    uint16_t n = (len > EDGE_SCRATCH_CAPACITY) ? EDGE_SCRATCH_CAPACITY : len;

    for (uint16_t i = 0; i < n; i++) {
        norm[i] = (float)signal[i] / ADC_MAX;
        if (norm[i] > 1.0f) norm[i] = 1.0f;
    }

    int best_start = -1, best_end = -1;
    float best_sum = 0.0f;
    int in_region = 0;
    uint16_t region_start = 0;

    for (uint16_t i = 0; i < n; i++) {
        if (norm[i] > runtime_params_get()->centroid_threshold && !in_region) {
            in_region = 1;
            region_start = i;
        } else if (norm[i] <= runtime_params_get()->centroid_threshold && in_region) {
            in_region = 0;
            uint16_t width = i - region_start;
            if (width >= MIN_REGION_WIDTH) {
                float sum = 0.0f;
                for (uint16_t j = region_start; j < i; j++) sum += norm[j];
                if (sum > best_sum) {
                    best_sum = sum;
                    best_start = region_start;
                    best_end = i;
                }
            }
        }
    }
    if (in_region) {
        uint16_t width = n - region_start;
        if (width >= MIN_REGION_WIDTH) {
            float sum = 0.0f;
            for (uint16_t j = region_start; j < n; j++) sum += norm[j];
            if (sum > best_sum) {
                best_start = region_start;
                best_end = n;
            }
        }
    }

    if (best_start >= 0) {
        float sum_w = 0.0f, sum_s = 0.0f, peak = 0.0f;
        for (int i = best_start; i < best_end; i++) {
            sum_w += (float)i * norm[i];
            sum_s += norm[i];
            if (norm[i] > peak) peak = norm[i];
        }
        if (sum_s > 0.0f) {
            c->position = sum_w / sum_s;
            c->peak = peak;
            c->valid = 1;
            return;
        }
    }
    c->position = 0.0f;
    c->peak = 0.0f;
    c->valid = 0;
}

void centroids_find(uint16_t *raw[8], const uint16_t *edge_len, Centroids *c)
{
    find_centroid(raw[EDGE_UP],       edge_len[EDGE_UP],       &c->up);
    find_centroid(raw[EDGE_DOWN],     edge_len[EDGE_DOWN],     &c->down);
    find_centroid(raw[EDGE_LEFT],     edge_len[EDGE_LEFT],     &c->left);
    find_centroid(raw[EDGE_RIGHT],    edge_len[EDGE_RIGHT],    &c->right);
    find_centroid(raw[EDGE_IN_UP],    edge_len[EDGE_IN_UP],    &c->in_up);
    find_centroid(raw[EDGE_IN_DOWN],  edge_len[EDGE_IN_DOWN],  &c->in_down);
    find_centroid(raw[EDGE_IN_LEFT],  edge_len[EDGE_IN_LEFT],  &c->in_left);
    find_centroid(raw[EDGE_IN_RIGHT], edge_len[EDGE_IN_RIGHT], &c->in_right);
}

#endif
