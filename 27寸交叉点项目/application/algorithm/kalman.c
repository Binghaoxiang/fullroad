/* 交点范围保护、异常确认和 One Euro 平滑；不修改质心或求交直线。 */
#include "kalman.h"
#include "config.h"
#include "runtime_params.h"
#include <math.h>
#include <string.h>

static float alpha_lp(float cutoff_hz, float dt)
{
    return dt / (dt + 1.0f / (6.28318531f * cutoff_hz));
}
static float clamp(float value, float low, float high)
{
    return fminf(high, fmaxf(low, value));
}
static void output(Kalman *k, Position *out)
{
    out->x = k->x;
    out->y = k->y;
    out->valid = 1;
}
static void reject(Kalman *k, Position *out, float elapsed)
{
    if (k->lost_cnt < UINT16_MAX) k->lost_cnt++;
    k->missing_s += elapsed;
    k->held = 0;
    k->motion_count = 0;
    /* 短暂保持最后一个真实结果，不进行速度外推。 */
    if (k->init && k->missing_s <= KALMAN_HOLD_SECONDS) {
        k->held = 1;
        output(k, out);
    } else {
        k->init = 0;
        k->pending = 0;
        out->x = out->y = 0.0f;
        out->valid = 0;
    }
}
void kalman_init(Kalman *k, float dt)
{
    memset(k, 0, sizeof(*k));
    k->dt = dt;
}

static void observe_axis(PositionAxisLock *s, const float *value,
                         uint8_t valid, float dt)
{
    if (!valid) {
        s->lost_s += dt;
        s->release_s = s->settle_s = 0.0f;
        if (s->lost_s > KALMAN_HOLD_SECONDS) memset(s, 0, sizeof(*s));
        return;
    }
    s->lost_s = 0.0f;
    uint8_t positive = 0, negative = 0, compared = 0;
    for (uint8_t i = 0; i < 4; i++) {
        uint8_t bit = (uint8_t)(1u << i);
        if (!(valid & bit)) continue;
        if (!(s->seen_mask & bit)) {
            s->anchor[i] = value[i];
            s->seen_mask |= bit;
            continue;
        }
        float delta = value[i] - s->anchor[i];
        compared++;
        if (delta > OUTPUT_LOCK_RELEASE_MM) positive++;
        if (delta < -OUTPUT_LOCK_RELEASE_MM) negative++;
    }
    /* Majority when 3/4 strips exist; a single noisy top/bottom pair must
     * not unlock the output against two unchanged, stable strips. */
    uint8_t support = (uint8_t)(compared / 2u + 1u);
    uint8_t moving = compared && (positive >= support || negative >= support);
    if (moving) {
        s->release_s += dt;
        s->settle_s = 0.0f;
        float confirm = compared >= 2u ? OUTPUT_LOCK_CONFIRM_S : OUTPUT_LOCK_SINGLE_S;
        if (!s->locked || s->release_s >= confirm) {
            s->locked = 0;
            s->release_s = 0.0f;
            for (uint8_t i = 0; i < 4; i++)
                if (valid & (uint8_t)(1u << i)) s->anchor[i] = value[i];
        }
    } else {
        s->release_s = 0.0f;
        if (!s->locked) {
            s->settle_s += dt;
            if (compared && s->settle_s >= OUTPUT_LOCK_SETTLE_S) s->locked = 1;
        }
    }
}

/* Movement is measured against EACH strip's own physical position. It is
 * independent of brightness weights, support-mask switches and installation
 * offsets. Lock X/Y separately: moving X must not reopen stationary Y noise. */
void kalman_observe_centroids(Kalman *k, const Centroids *c, float dt)
{
    k->motion_observed = 1;
    if (!runtime_params_get()->position_filter_enable) {
        memset(k->axis_lock, 0, sizeof(k->axis_lock));
        return;
    }
    if (!isfinite(dt) || dt <= 0.0f) dt = 0.016f;
    dt = clamp(dt, 0.002f, 0.25f);
    const Centroid *edge[8] = {&c->up, &c->down, &c->in_up, &c->in_down,
                              &c->left, &c->right, &c->in_left, &c->in_right};
    const uint8_t identity[8] = {EDGE_UP, EDGE_DOWN, EDGE_IN_UP, EDGE_IN_DOWN,
                                 EDGE_LEFT, EDGE_RIGHT, EDGE_IN_LEFT, EDGE_IN_RIGHT};
    for (uint8_t axis = 0; axis < 2; axis++) {
        float value[4] = {0}; uint8_t mask = 0;
        for (uint8_t i = 0; i < 4; i++) {
            uint8_t e = axis * 4u + i;
            if (!edge[e]->valid || !isfinite(edge[e]->position)) continue;
            value[i] = runtime_params_map_edge(identity[e], edge[e]->position);
            if (isfinite(value[i])) mask |= (uint8_t)(1u << i);
        }
        observe_axis(&k->axis_lock[axis], value, mask, dt);
    }
}

void kalman_update(Kalman *k, Position *z, Position *out)
{
    float elapsed = (isfinite(k->dt) && k->dt > 0.0f) ? k->dt : 0.06f;
    float dt = clamp(elapsed, 0.002f, 0.25f);
    k->held = 0;
    uint8_t observed = k->motion_observed;
    k->motion_observed = 0;
    /* 5mm内的小幅越界贴边；大幅越界拒绝，不伪造角落坐标。 */
    if (!z->valid || !isfinite(z->x) || !isfinite(z->y) ||
        z->x < -PRODUCT_SCREEN_MARGIN_MM ||
        z->x > SCREEN_W + PRODUCT_SCREEN_MARGIN_MM ||
        z->y < -PRODUCT_SCREEN_MARGIN_MM ||
        z->y > SCREEN_H + PRODUCT_SCREEN_MARGIN_MM) {
        k->pending = 0;
        reject(k, out, elapsed);
        return;
    }
    float zx = clamp(z->x, 0.0f, SCREEN_W);
    float zy = clamp(z->y, 0.0f, SCREEN_H);
    if (!k->init) {
        memset(k->axis_lock, 0, sizeof(k->axis_lock));
        k->x = k->last_zx = zx;
        k->y = k->last_zy = zy;
        k->dx = k->dy = 0.0f;
        k->path_speed = 0.0f;
        k->missing_s = 0.0f;
        k->lost_cnt = 0;
        k->pending = 0;
        k->init = 1;
        output(k, out);
        return;
    }
    if (observed && runtime_params_get()->position_filter_enable) {
        if (k->axis_lock[0].locked) {
            zx = k->x;
            k->last_zx = k->x;
            k->dx = 0.0f;
        }
        if (k->axis_lock[1].locked) {
            zy = k->y;
            k->last_zy = k->y;
            k->dy = 0.0f;
        }
        if (k->axis_lock[0].locked && k->axis_lock[1].locked) {
            k->path_speed = 0.0f;
            k->motion_count = 0;
        }
    }
    float ux = zx - k->last_zx;
    float uy = zy - k->last_zy;
    float distance = hypotf(ux, uy);
    /* Vector velocity shrinks at circle turns/reversals even when the pen
       keeps moving. Gate on travelled speed as well, otherwise a valid arc
       is held and then released as one much larger displacement. */
    float speed = fmaxf(hypotf(k->dx, k->dy), k->path_speed);
    float jump_cap = runtime_params_get()->position_jump_mm;
    if (!isfinite(jump_cap) || jump_cap < KALMAN_GATE_MIN_MM)
        jump_cap = KALMAN_GATE_MIN_MM;
    float gate = clamp(4.0f + 3.0f * speed * dt,
                       KALMAN_GATE_MIN_MM, jump_cap);
    if (distance > gate) {
        uint8_t confirmed = 0;
        if (k->pending) {
            float vx = k->pending_x - k->last_zx;
            float vy = k->pending_y - k->last_zy;
            float previous_distance = hypotf(vx, vy);
            /* 新位置连续一致，或快速移动方向连续一致，才接受。 */
            confirmed = hypotf(zx - k->pending_x, zy - k->pending_y)
                            <= KALMAN_PENDING_MM;
            if (!confirmed && previous_distance > gate &&
                distance >= previous_distance * 0.25f &&
                distance <= previous_distance * 3.0f &&
                hypotf(zx - k->pending_x, zy - k->pending_y) <=
                    KALMAN_MAX_SPEED_MMPS * (dt + k->missing_s) &&
                ux * vx + uy * vy >= 0.0f)
                confirmed = 1;
        }
        if (!confirmed) {
            k->pending_x = zx;
            k->pending_y = zy;
            k->pending = 1;
            reject(k, out, elapsed);
            return;
        }
    }
    k->pending = 0;
    k->lost_cnt = 0;
    float observation_dt = clamp(dt + k->missing_s, 0.002f, 0.5f);
    k->missing_s = 0.0f;
    float ad = alpha_lp(KALMAN_D_CUTOFF, observation_dt);
    k->dx += ad * (ux / observation_dt - k->dx);
    k->dy += ad * (uy / observation_dt - k->dy);
    k->path_speed += ad * (distance / observation_dt - k->path_speed);
    k->path_speed = clamp(k->path_speed, 0.0f, KALMAN_MAX_SPEED_MMPS);
    float directed_speed = hypotf(k->dx, k->dy);
    if (directed_speed > 8.0f && directed_speed > 0.80f * k->path_speed) {
        if (k->motion_count < 3u) k->motion_count++;
    } else k->motion_count = 0;
    k->last_zx = zx;
    k->last_zy = zy;
    float mx = zx - k->x;
    float my = zy - k->y;
    if (runtime_params_get()->position_filter_enable) {
        /* 静止小死区；慢移动累积超过死区后仍能跟随。 */
        if (hypotf(mx, my) <= KALMAN_STILL_MM) {
            output(k, out);
            return;
        }
        /* One gain for both axes preserves the direction of a measured arc.
           Separate X/Y gains stall the turning axis and distort circles. */
        float gain = alpha_lp(KALMAN_MIN_CUTOFF +
                              KALMAN_BETA * directed_speed, dt);
        /* Confirmed coherent motion follows immediately; alternating jitter
         * has large travelled speed but small net velocity and stays smooth. */
        if (k->motion_count >= 3u && gain < 0.90f) gain = 0.90f;
        /* Absolute travelled speed counts back-and-forth noise as motion.
         * Signed velocity cancels that noise. Do not bypass smoothing merely
         * because acquisition runs in LOW_LATENCY mode. */
        mx *= gain;
        my *= gain;
    }
    /* 确认后连续追踪，不直接重置到大位移的新位置。 */
    float step = hypotf(mx, my);
    float maximum_step = KALMAN_MAX_SPEED_MMPS * dt;
    /* Resume progressively after a rejected sample instead of consuming
       all accumulated displacement in one frame. This budget scales with
       measured motion and dt; it is not a fixed per-frame speed setting. */
    float motion_step = fmaxf(KALMAN_GATE_MIN_MM,
                             KALMAN_RECOVERY_STEP_GAIN * k->path_speed * dt);
    maximum_step = fminf(maximum_step, motion_step);
    if (step > maximum_step) {
        mx *= maximum_step / step;
        my *= maximum_step / step;
    }
    k->x = clamp(k->x + mx, 0.0f, SCREEN_W);
    k->y = clamp(k->y + my, 0.0f, SCREEN_H);
    output(k, out);
}
