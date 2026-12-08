/* 每边质心稳定：同一方向共享运动增益，不强制各边坐标相等。
 * 无固定三帧中值延迟；不外推丢失的质心；标定映射仍使用本边真实质心。 */
#include "centroid_filter.h"
#include "config.h"
#include "runtime_params.h"
#include <math.h>
#include <string.h>

typedef struct {
    float pos, last_raw, dx, pending_pos;
    uint8_t init, pending;
} CentroidFilter;
static CentroidFilter cf[8];
static float alpha_lp(float cutoff, float dt)
{
    return dt / (dt + 1.0f / (6.28318531f * cutoff));
}
void centroid_filter_init(void)
{
    memset(cf, 0, sizeof(cf));
}
void centroid_filter_apply(Centroids *c, float dt)
{
    if (!isfinite(dt) || dt < 0.002f) dt = 0.002f;
    if (dt > 0.5f) dt = 0.5f;
    Centroid *a[8] = {&c->up,&c->down,&c->left,&c->right,
                     &c->in_up,&c->in_down,&c->in_left,&c->in_right};
    uint8_t positive[2] = {0}, negative[2] = {0};
    float velocity[2][4] = {{0}};
    uint8_t count[2] = {0};
    for (uint8_t e = 0; e < 8; e++) {
        CentroidFilter *f = &cf[e];
        if (!a[e]->valid || !isfinite(a[e]->position)) {
            f->init = f->pending = 0; /* 不让丢帧期间的速度外推污染下一次真实位置 */
            a[e]->valid = 0;
            continue;
        }
        float z = a[e]->position;
        if (!f->init) {
            f->pos = f->last_raw = z;
            f->dx = 0;
            f->init = 1;
        }
        float delta = z - f->last_raw;
        f->dx += alpha_lp(CF_D_CUTOFF, dt) * (delta / dt - f->dx);
        uint8_t axis = e % 4u < 2u ? 0u : 1u;
        /* Opposite PCBs can count their diodes in opposite directions.
         * Compare physical motion, not raw index signs. Express velocity in
         * nominal 6 mm pitches so existing cutoff/gain units stay unchanged. */
        float local_mm = runtime_params_map_edge(e, z + 0.5f) -
                         runtime_params_map_edge(e, z - 0.5f);
        if (!isfinite(local_mm) || fabsf(local_mm) < 0.01f) continue;
        float physical_velocity = f->dx * local_mm / 6.0f;
        if (physical_velocity > 1.5f) positive[axis]++;
        if (physical_velocity < -1.5f) negative[axis]++;
        velocity[axis][count[axis]++] = physical_velocity;
    }
    float speed[2] = {0};
    for (uint8_t axis = 0; axis < 2; axis++) {
        for (uint8_t i = 1; i < count[axis]; i++) {
            float v = velocity[axis][i]; uint8_t j = i;
            while (j && velocity[axis][j-1] > v) {
                velocity[axis][j] = velocity[axis][j-1]; j--;
            }
            velocity[axis][j] = v;
        }
        uint8_t n = count[axis];
        if (n) speed[axis] = fabsf((velocity[axis][(n-1)/2] + velocity[axis][n/2]) * 0.5f);
    }
    for (uint8_t e = 0; e < 8; e++) {
        if (!a[e]->valid) continue;
        CentroidFilter *f = &cf[e];
        float z = a[e]->position;
        uint8_t axis = e % 4u < 2u ? 0u : 1u;
        uint8_t votes = (uint8_t)(count[axis] / 2u + 1u);
        uint8_t moving = (positive[axis] >= votes || negative[axis] >= votes) && speed[axis] > 1.5f;
        /* Signed median velocity rejects one noisy strip; unlike max(abs(v)),
         * stationary jitter cannot automatically open every edge's filter. */
        float gain = alpha_lp(3.0f + (moving ? 2.0f * speed[axis] : 0.0f), dt);
        if (moving && speed[axis] > 8.0f && gain < 0.90f) gain = 0.90f;
        /* A lone large peak relocation needs a second consistent sample.
         * Coherent multi-edge movement never waits for this confirmation. */
        if (fabsf(z - f->pos) > 4.0f && !moving) {
            uint8_t confirmed = f->pending &&
                (fabsf(z - f->pending_pos) < 0.75f ||
                 ((z-f->pending_pos) * (f->pending_pos-f->pos) > 0.0f &&
                  fabsf(z-f->pending_pos) < 4.0f));
            f->pending_pos = z;
            f->pending = 1;
            if (!confirmed) {
                f->last_raw = z;
                /* The old lobe is absent from this measurement. Do not label
                 * a held old coordinate as a current measured centroid. */
                a[e]->valid = 0;
                continue;
            }
            /* Confirmed relocation starts a new track. Interpolating between
             * two distant lobes invents coordinates with no optical support. */
            f->pos = f->last_raw = z;
            f->dx = 0.0f;
            f->pending = 0;
            a[e]->position = z;
            continue;
        }
        f->pending = 0;
        if (moving || fabsf(z - f->pos) > 0.025f)
            f->pos += gain * (z - f->pos);
        f->last_raw = z;
        a[e]->position = f->pos;
    }
}
