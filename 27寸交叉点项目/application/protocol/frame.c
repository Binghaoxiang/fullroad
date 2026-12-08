// frame.c
#include "frame.h"
#include "bsp_uart.h"
#include <string.h>
#include "config.h"
#include "runtime_params.h"
#include "can_proto.h"
#include "board_map.h"
#include <math.h>

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
    /* CCITT-FALSE, two nibble lookups per byte; same wire checksum. */
    static const uint16_t table[16] = {
        0x0000,0x1021,0x2042,0x3063,0x4084,0x50A5,0x60C6,0x70E7,
        0x8108,0x9129,0xA14A,0xB16B,0xC18C,0xD1AD,0xE1CE,0xF1EF
    };
    uint16_t crc = 0xFFFFu;
    while (len--) {
        crc ^= (uint16_t)*data++ << 8;
        crc = (uint16_t)((crc << 4) ^ table[crc >> 12]);
        crc = (uint16_t)((crc << 4) ^ table[crc >> 12]);
    }
    return crc;
}

static void put_u16(uint8_t *buf, int *idx, uint16_t v)
{
    buf[(*idx)++] = (uint8_t)(v & 0xFFu);
    buf[(*idx)++] = (uint8_t)(v >> 8);
}

static void put_u32(uint8_t *buf, int *idx, uint32_t v)
{
    memcpy(&buf[*idx], &v, 4);
    *idx += 4;
}

void frame_send_fast_position(Position *p, const PositionDebug *dbg,
                              uint32_t sequence, uint32_t tick_ms)
{
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    uint32_t start = can_proto_timing_cycles();
    uint8_t buf[38] = {0xAAu, 0x58u, 1u, 30u};
    int idx = 4;
    uint8_t flags = (p->valid ? 1u : 0u) | ((dbg && dbg->cross_source == 2u) ? 2u : 0u);
    put_u32(buf, &idx, sequence); put_u32(buf, &idx, tick_ms);
    memcpy(&buf[idx], &p->x, 4); idx += 4;
    memcpy(&buf[idx], &p->y, 4); idx += 4;
    buf[idx++] = flags;
    put_u32(buf, &idx, can_proto_get_timing()->stage_us[7]);
    UartOutputTiming previous;
    bsp_uart_get_output_timing(&previous);
    put_u32(buf, &idx, previous.sequence);
    put_u32(buf, &idx, previous.elapsed_us);
    buf[idx++] = (uint8_t)previous.flags;
    uint16_t crc = crc16_ccitt(&buf[2], (uint16_t)(idx - 2));
    put_u16(buf, &idx, crc);
    buf[idx++] = FRAME_FOOTER_0; buf[idx++] = FRAME_FOOTER_1;
    bsp_uart_submit_position(buf, (uint8_t)idx, sequence, can_proto_timing_get_origin(),
                             flags, can_proto_timing_elapsed(start));
#else
    (void)p; (void)dbg; (void)sequence; (void)tick_ms;
#endif
}

void frame_send_position(Position *p)
{
    static uint8_t buf[FRAME_POS_LEN];  // 改成static
    uint8_t checksum = 0;

    buf[0] = FRAME_HEADER_0;
    buf[1] = FRAME_HEADER_1;
    memcpy(&buf[2], &p->x, 4);
    memcpy(&buf[6], &p->y, 4);
    buf[10] = p->valid;
    for (int i = 2; i < 11; i++) checksum ^= buf[i];
    buf[11] = checksum;
    buf[12] = FRAME_FOOTER_0;
    buf[13] = FRAME_FOOTER_1;

    bsp_uart_send(buf, FRAME_POS_LEN);
}

void frame_send_raw(uint16_t *raw[8], const uint16_t *edge_len)
{
    static uint8_t buf[FRAME_RAW_LEN];
    uint8_t checksum = 0;
    int idx = 2;

    buf[0] = FRAME_HEADER_0;
    buf[1] = FRAME_HEADER_1;

    // 顺序: UP → DOWN → LEFT → RIGHT → IN_UP → IN_DOWN → IN_LEFT → IN_RIGHT
    uint8_t order[8] = {
        EDGE_UP, EDGE_DOWN, EDGE_LEFT, EDGE_RIGHT,
        EDGE_IN_UP, EDGE_IN_DOWN, EDGE_IN_LEFT, EDGE_IN_RIGHT
    };
    for (int j = 0; j < 8; j++) {
        int e = order[j];
        for (uint16_t i = 0; i < edge_len[e]; i++) {
            buf[idx++] = (uint8_t)(raw[e][i] & 0xFF);
            buf[idx++] = (uint8_t)((raw[e][i] >> 8) & 0xFF);
        }
    }

    for (int i = 2; i < idx; i++) checksum ^= buf[i];
    buf[idx++] = checksum;
    buf[idx++] = FRAME_FOOTER_0;
    buf[idx++] = FRAME_FOOTER_1;

    bsp_uart_send(buf, idx);
}

// 单帧下发：原始波形(8边) + 8边质心 + 坐标 + 交点调试。供上位机一次性同步显示波形、质心数值、光斑坐标
void frame_send_full(uint16_t *raw[8], const uint16_t *edge_len, Centroids *c, Position *p, const PositionDebug *dbg)
{
    static uint8_t buf[FRAME_FULL_LEN];
    uint8_t checksum = 0;
    int idx = 2;

    buf[0] = FRAME_HEADER_0;
    buf[1] = FRAME_HEADER_1;

    // 1) 原始波形，顺序与 frame_send_raw 一致
    uint8_t order[8] = {
        EDGE_UP, EDGE_DOWN, EDGE_LEFT, EDGE_RIGHT,
        EDGE_IN_UP, EDGE_IN_DOWN, EDGE_IN_LEFT, EDGE_IN_RIGHT
    };
    for (int j = 0; j < 8; j++) {
        int e = order[j];
        for (uint16_t i = 0; i < edge_len[e]; i++) {
            buf[idx++] = (uint8_t)(raw[e][i] & 0xFF);
            buf[idx++] = (uint8_t)((raw[e][i] >> 8) & 0xFF);
        }
    }

    // 2) 8 边质心（顺序同上）
    Centroid *cs[8] = {
        &c->up, &c->down, &c->left, &c->right,
        &c->in_up, &c->in_down, &c->in_left, &c->in_right
    };
    for (int e = 0; e < 8; e++) {
        memcpy(&buf[idx], &cs[e]->position, 4); idx += 4;
        memcpy(&buf[idx], &cs[e]->peak, 4);     idx += 4;
        buf[idx++] = cs[e]->valid;
    }

    // 3) 坐标
    memcpy(&buf[idx], &p->x, 4); idx += 4;
    memcpy(&buf[idx], &p->y, 4); idx += 4;
    buf[idx++] = p->valid;

    // 4) 交点调试数据；旧全帧布局中的融合字段仅保留零占位。
    if (dbg) {
        const float zero = 0.0f;
        memcpy(&buf[idx], &dbg->x_line, 4);  idx += 4;
        memcpy(&buf[idx], &dbg->y_line, 4);  idx += 4;
        /* 旧全帧格式保留两个零占位，避免改变其固定帧长度。 */
        memcpy(&buf[idx], &zero, 4); idx += 4;
        memcpy(&buf[idx], &zero, 4); idx += 4;
        buf[idx++] = dbg->have_x;
        buf[idx++] = dbg->have_y;
    }

    for (int i = 2; i < idx; i++) checksum ^= buf[i];
    buf[idx++] = checksum;
    buf[idx++] = FRAME_FOOTER_0;
    buf[idx++] = FRAME_FOOTER_1;

    bsp_uart_send(buf, idx);
}
// 候选调试帧：原始波形 + n_cand[8] + 每候选 8B；
// 仅供调试模式使用，产品仍走 14B 帧/全帧方式传输。
void frame_send_candidates(uint16_t *raw[8], const uint16_t *edge_len,
                           const EdgeCandidates cand[8],
                           const SelectionResult *sel)
{
    static uint8_t buf[FRAME_CAND_MAX_LEN];
    uint8_t checksum = 0;
    int idx = 2;
    uint8_t order[8] = {
        EDGE_UP, EDGE_DOWN, EDGE_LEFT, EDGE_RIGHT,
        EDGE_IN_UP, EDGE_IN_DOWN, EDGE_IN_LEFT, EDGE_IN_RIGHT
    };

    buf[0] = FRAME_HEADER_0;
    buf[1] = FRAME_HEADER_1;

    for (int j = 0; j < 8; j++) {
        int e = order[j];
        for (uint16_t i = 0; i < edge_len[e]; i++) {
            buf[idx++] = (uint8_t)(raw[e][i] & 0xFF);
            buf[idx++] = (uint8_t)((raw[e][i] >> 8) & 0xFF);
        }
    }

    int n_off = idx;
    for (int j = 0; j < 8; j++) {
        int e = order[j];
        uint8_t n = cand[e].n;
        if (n > MAX_CAND) n = MAX_CAND;
        buf[idx++] = n;
    }

    for (int j = 0; j < 8; j++) {
        int e = order[j];
        uint8_t n = buf[n_off + j];
        for (uint8_t k = 0; k < n; k++) {
            const EdgeCandidate *c = &cand[e].c[k];
            float pos = c->pos;
            float pkf = c->peak * 10000.0f;
            uint16_t peak;
            uint8_t width = (uint8_t)(c->width + 0.5f);
            uint8_t q = (uint8_t)(c->quality * 127.0f);
            if (pkf > 65535.0f) pkf = 65535.0f;
            peak = (uint16_t)pkf;
            if (width == 0) width = 1;
            if (q > 127) q = 127;
            if (c->saturated) q |= 0x80;
            memcpy(&buf[idx], &pos, 4); idx += 4;
            memcpy(&buf[idx], &peak, 2); idx += 2;
            buf[idx++] = width;
            buf[idx++] = q;
        }
    }

    // 选择结果：sel_idx[8] + mask/n/hq/mode + x/y/residual/confidence
    // + x_line/y_line/line_valid + cross_lines/source/conf/diff
    if (sel) {
        for (int j = 0; j < 8; j++) buf[idx++] = sel->sel_idx[j];
        buf[idx++] = sel->support_mask;
        buf[idx++] = sel->n_support;
        buf[idx++] = sel->hq_support;
        buf[idx++] = sel->mode;
        memcpy(&buf[idx], &sel->x, 4); idx += 4;
        memcpy(&buf[idx], &sel->y, 4); idx += 4;
        memcpy(&buf[idx], &sel->residual, 4); idx += 4;
        memcpy(&buf[idx], &sel->confidence, 4); idx += 4;
        memcpy(&buf[idx], &sel->x_line, 4); idx += 4;
        memcpy(&buf[idx], &sel->y_line, 4); idx += 4;
        buf[idx++] = sel->line_valid;
        buf[idx++] = sel->cross_lines;
        buf[idx++] = sel->cross_source;
        memcpy(&buf[idx], &sel->cross_conf, 4); idx += 4;
        memcpy(&buf[idx], &sel->cross_diff, 4); idx += 4;
    } else {
        for (int j = 0; j < 8; j++) buf[idx++] = 0xFF;
        buf[idx++] = 0; buf[idx++] = 0; buf[idx++] = 0; buf[idx++] = 0;
        float zero = 0.0f;
        for (int j = 0; j < 6; j++) { memcpy(&buf[idx], &zero, 4); idx += 4; }
        buf[idx++] = 0;
        buf[idx++] = 0;
        buf[idx++] = 0;
        for (int j = 0; j < 2; j++) { memcpy(&buf[idx], &zero, 4); idx += 4; }
    }

    for (int i = 2; i < idx; i++) checksum ^= buf[i];
    buf[idx++] = checksum;
    buf[idx++] = FRAME_FOOTER_0;
    buf[idx++] = FRAME_FOOTER_1;

    bsp_uart_send(buf, idx);
}

void frame_send_diagnostic(uint16_t *processed[8], const uint16_t *edge_len,
                           Centroids *c,
                           Position *p, const PositionDebug *dbg,
                           const EdgeCandidates candidates[8],
                           const SelectionResult *selection,
                           uint32_t sequence, uint32_t tick_ms)
{
#if MCU_IS_MASTER
    static uint8_t buf[FRAME_DIAG_MAX_LEN];
#if MCU_IS_MASTER && FAST_POSITION_ENABLE
    if (!bsp_uart_diagnostic_available()) return;
#endif
#if MCU_IS_MASTER
    uint32_t pack_start = can_proto_timing_cycles();
#endif
    uint8_t order[EDGE_COUNT] = {
        EDGE_UP, EDGE_DOWN, EDGE_LEFT, EDGE_RIGHT,
        EDGE_IN_UP, EDGE_IN_DOWN, EDGE_IN_LEFT, EDGE_IN_RIGHT
    };
    Centroid *cs[EDGE_COUNT] = {
        &c->up, &c->down, &c->left, &c->right,
        &c->in_up, &c->in_down, &c->in_left, &c->in_right
    };
    uint16_t points = 0;
    int idx = 0;

    for (uint8_t j = 0; j < EDGE_COUNT; j++) points += edge_len[order[j]];
    const CanBoardDiagnostic *observation = can_proto_get_board_diagnostic();
    uint8_t observation_n = observation->requested ? observation->count : 0u;
    uint16_t observation_bytes = 16u + 4u * observation_n;
    uint16_t payload_len = (uint16_t)(DIRECT_PAIR_WIRE_BYTES + INCIDENCE_WIRE_BYTES + observation_bytes + points * 2u +
                           FRAME_DIAG_CENTROID_BYTES +
                           FRAME_DIAG_MAPPED_BYTES +
                           FRAME_DIAG_POSITION_BYTES +
                           FRAME_DIAG_DEBUG_BYTES +
                           FRAME_DIAG_CAND_BYTES +
                           FRAME_DIAG_PARAM_BYTES + FRAME_DIAG_TIMING_BYTES);

    buf[idx++] = FRAME_DIAG_HEADER_0;
    buf[idx++] = FRAME_DIAG_HEADER_1;
    buf[idx++] = FRAME_DIAG_VERSION;
    buf[idx++] = FRAME_DIAG_TYPE_SNAPSHOT;
    put_u16(buf, &idx, payload_len);
    put_u32(buf, &idx, sequence);
    put_u32(buf, &idx, tick_ms);
    put_u16(buf, &idx, FRAME_DIAG_FLAGS);
    buf[idx++] = EDGE_COUNT;
#if MCU_IS_MASTER
    /* The formerly reserved byte reports edges received in this acquisition
       cycle.  It distinguishes an actual zero waveform from missing CAN data. */
    buf[idx++] = can_proto_get_cycle_edge_mask();
#else
    buf[idx++] = 0;
#endif
    for (uint8_t j = 0; j < EDGE_COUNT; j++) put_u16(buf, &idx, edge_len[order[j]]);

    // Board-processed values used by the positioning pipeline and UI.
    for (uint8_t j = 0; j < EDGE_COUNT; j++) {
        uint8_t e = order[j];
        for (uint16_t i = 0; i < edge_len[e]; i++) put_u16(buf, &idx, processed[e][i]);
    }

    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        memcpy(&buf[idx], &cs[e]->position, 4); idx += 4;
        memcpy(&buf[idx], &cs[e]->peak, 4); idx += 4;
        buf[idx++] = cs[e]->valid;
    }
    /* Exact per-edge millimetre coordinate consumed by product geometry.
       The UI must display this value instead of rebuilding an obsolete
       independent calibration curve from raw nodes.  Invalid centroids use
       NaN, preserving the distinction from a legitimate zero coordinate. */
    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        float mapped = cs[e]->valid
                     ? runtime_params_map_edge(e, cs[e]->position)
                     : NAN;
        memcpy(&buf[idx], &mapped, 4); idx += 4;
    }
    memcpy(&buf[idx], &p->x, 4); idx += 4;
    memcpy(&buf[idx], &p->y, 4); idx += 4;
    buf[idx++] = p->valid;

    if (dbg) {
        memcpy(&buf[idx], &dbg->x_line, 4); idx += 4;
        memcpy(&buf[idx], &dbg->y_line, 4); idx += 4;
        buf[idx++] = dbg->have_x;
        buf[idx++] = dbg->have_y;
        memcpy(&buf[idx], &dbg->x_cross_out, 4); idx += 4;
        memcpy(&buf[idx], &dbg->y_cross_out, 4); idx += 4;
        buf[idx++] = dbg->cross_out_valid;
        buf[idx++] = dbg->cross_source;
        buf[idx++] = dbg->cross_lines;
        memcpy(&buf[idx], &dbg->cross_conf, 4); idx += 4;
        memcpy(&buf[idx], &dbg->cross_diff, 4); idx += 4;
        for (uint8_t side = 0; side < 4; side++) {
            memcpy(&buf[idx], &dbg->line_x1[side], 4); idx += 4;
            memcpy(&buf[idx], &dbg->line_y1[side], 4); idx += 4;
            memcpy(&buf[idx], &dbg->line_x2[side], 4); idx += 4;
            memcpy(&buf[idx], &dbg->line_y2[side], 4); idx += 4;
        }
        buf[idx++] = dbg->line_valid_mask;
    } else {
        memset(&buf[idx], 0, FRAME_DIAG_DEBUG_BYTES);
        idx += FRAME_DIAG_DEBUG_BYTES;
    }

    /* All candidate detection and selection is firmware-owned.  The UI only
       renders this result and never searches the waveform itself. */
    for (uint8_t e = 0; e < EDGE_COUNT; e++) buf[idx++] = candidates[e].n;
    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        for (uint8_t k = 0; k < MAX_CAND; k++) {
            const EdgeCandidate *ce = &candidates[e].c[k];
            float zero = 0.0f;
            const float *pos = (k < candidates[e].n) ? &ce->pos : &zero;
            const float *peak = (k < candidates[e].n) ? &ce->peak : &zero;
            const float *width = (k < candidates[e].n) ? &ce->width : &zero;
            const float *quality = (k < candidates[e].n) ? &ce->quality : &zero;
            memcpy(&buf[idx], pos, 4); idx += 4;
            memcpy(&buf[idx], peak, 4); idx += 4;
            memcpy(&buf[idx], width, 4); idx += 4;
            memcpy(&buf[idx], quality, 4); idx += 4;
            buf[idx++] = (k < candidates[e].n) ? ce->valid : 0;
        }
    }
    if (selection) {
        for (uint8_t e = 0; e < EDGE_COUNT; e++) buf[idx++] = selection->sel_idx[e];
        buf[idx++] = selection->mode;
        buf[idx++] = selection->support_mask;
        memcpy(&buf[idx], &selection->confidence, 4); idx += 4;
        memcpy(&buf[idx], &selection->score, 4); idx += 4;
        memcpy(&buf[idx], &selection->residual, 4); idx += 4;
        memcpy(&buf[idx], &selection->x, 4); idx += 4;
        memcpy(&buf[idx], &selection->y, 4); idx += 4;
    } else {
        memset(&buf[idx], 0, EDGE_COUNT + 2 + 4 * 5);
        for (uint8_t e = 0; e < EDGE_COUNT; e++) buf[idx + e] = 0xFF;
        idx += EDGE_COUNT + 2 + 4 * 5;
    }

    runtime_params_encode(&buf[idx]);
    idx += FRAME_DIAG_PARAM_BYTES;

    /* v5 timing extension; explicit encoding avoids C struct padding. */
    buf[idx++] = 4; /* detailed timing + measured scan count/window */
    buf[idx++] = TOTAL_MCU_COUNT;
    buf[idx++] = MY_EDGE;
    buf[idx++] = MY_SEGMENT;
#if MCU_IS_MASTER
    const CanCycleTiming *timing = can_proto_get_timing();
    put_u32(buf, &idx, timing->period_us);
    put_u32(buf, &idx, timing->local_scan_us);
    put_u32(buf, &idx, timing->previous_pack_us); /* previous frame, explicit in UI */
    put_u32(buf, &idx, huart2.Init.BaudRate);
    for (uint8_t i = 0; i < CAN_TIMING_STAGES; i++)
        put_u32(buf, &idx, timing->stage_us[i]);
    UartOutputTiming output;
    bsp_uart_get_output_timing(&output);
    put_u32(buf, &idx, output.sequence);
    put_u32(buf, &idx, output.elapsed_us);
    put_u32(buf, &idx, output.flags);
    put_u32(buf, &idx, output.pack_us);
    put_u32(buf, &idx, output.start_us);
    put_u32(buf, &idx, output.tx_us);
    for (uint8_t i = 0; i < CAN_TIMING_FINE_STAGES; i++)
        put_u32(buf, &idx, timing->fine_us[i]);
    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        for (uint8_t s = 0; s < board_edge_seg_total(e); s++) {
            uint32_t first = timing->first_us[e][s];
            uint32_t last = timing->complete_us[e][s];
            buf[idx++] = e;
            buf[idx++] = s;
            buf[idx++] = (uint8_t)board_seg_sensors(e, s);
            buf[idx++] = (first != UINT32_MAX ? 1u : 0u) |
                         (last != UINT32_MAX ? 2u : 0u) |
                         ((e == MY_EDGE && s == MY_SEGMENT) ? 4u : 0u) |
                         (timing->acquire_us[e][s] != UINT32_MAX ? 8u : 0u) |
                         (timing->board_phase_us[e][s][0] != UINT32_MAX ? 16u : 0u);
            put_u32(buf, &idx, first);
            put_u32(buf, &idx, last);
            put_u32(buf, &idx, timing->acquire_us[e][s]);
            for (uint8_t i = 0; i < CAN_BOARD_PHASES; i++)
                put_u32(buf, &idx, timing->board_phase_us[e][s][i]);
            memcpy(&buf[idx], timing->scan_meta[e][s], 4); idx += 4;
        }
    }
#else
    memset(&buf[idx], 0, FRAME_DIAG_TIMING_BYTES - 4);
    idx += FRAME_DIAG_TIMING_BYTES - 4;
#endif

    /* Same acquisition cycle as the product waveforms above. Missing fragments
       have explicit status; zero-filled arrays must never masquerade as dark. */
    buf[idx++]=1u;
    buf[idx++]=observation->requested ? observation->edge : 0xFFu;
    buf[idx++]=observation->segment; buf[idx++]=observation_n;
    put_u16(buf, &idx, observation->cycle);
    uint8_t reversed=0u;
    if ((observation->edge==EDGE_DOWN && REVERSE_EDGE_DOWN) ||
        (observation->edge==EDGE_IN_DOWN && REVERSE_EDGE_IN_DOWN) ||
        (observation->edge==EDGE_LEFT && REVERSE_EDGE_LEFT) ||
        (observation->edge==EDGE_IN_LEFT && REVERSE_EDGE_IN_LEFT)) reversed=4u;
    buf[idx++]=(observation->requested ? 1u : 0u) |
               (observation->fragments==0x3Fu ? 2u : 0u) | reversed;
    buf[idx++]=observation->mode;
    memcpy(buf+idx, &observation->mask, 8); idx+=8;
    for(uint8_t i=0;i<observation_n;i++)put_u16(buf,&idx,observation->before[i]);
    for(uint8_t i=0;i<observation_n;i++)put_u16(buf,&idx,observation->after[i]);
    /* New geometry and angle inversion share this frame's selected pairs.
       Do not rerun selection at the slower diagnostic publishing rate. */
    if(direct_pair_mode()) memcpy(buf+idx,direct_pair_incidence(),INCIDENCE_WIRE_BYTES);
    else incidence_encode(buf+idx,c,can_proto_get_cycle_edge_mask());
    idx+=INCIDENCE_WIRE_BYTES;
    direct_pair_encode(buf+idx);idx+=DIRECT_PAIR_WIRE_BYTES;
    uint16_t crc = crc16_ccitt(&buf[2], (uint16_t)(idx - 2));
    put_u16(buf, &idx, crc);
    buf[idx++] = FRAME_FOOTER_0;
    buf[idx++] = FRAME_FOOTER_1;
#if MCU_IS_MASTER
    can_proto_timing_pack_done(pack_start);
#if FAST_POSITION_ENABLE
    bsp_uart_submit_diagnostic(buf, (uint16_t)idx, sequence);
    return;
#else
    bsp_uart_track_frame(sequence, can_proto_timing_get_origin(), (p->valid ? 1u : 0u) | ((dbg && dbg->cross_source == 2u) ? 2u : 0u), can_proto_get_timing()->previous_pack_us);
#endif
#endif
    bsp_uart_send(buf, (uint16_t)idx);
#endif
}
