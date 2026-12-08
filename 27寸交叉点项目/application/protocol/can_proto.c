#include "can_proto.h"
#include "bsp_can.h"
#include "board_map.h"
#include "bsp_sensor.h"
#include "bsp_uart.h"
#include "fast_path.h"
#include "runtime_params.h"
#include <string.h>
#include "stm32g4xx_hal.h"
#include <stdio.h>

#define MAX_SEG 4
static uint16_t fast_cycle;
static uint8_t fast_cycle_flags;
static uint8_t diagnostic_target_edge = 0xFFu, diagnostic_target_segment;
static uint16_t diagnostic_request_cycle;
uint8_t can_proto_board_diagnostic_requested(void)
{
    return LOW_LATENCY_ENABLE && (fast_cycle_flags & CAN_FAST_DIAGNOSTIC) &&
           diagnostic_request_cycle == fast_cycle && diagnostic_target_edge == MY_EDGE &&
           diagnostic_target_segment == MY_SEGMENT;
}
static uint64_t diagnostic_wire_mask(void)
{
    uint64_t mask = bsp_sensor_get_scan_mask();
#if MY_MIRROR
    uint64_t reverse = 0;
    for (uint8_t i=0; i<SEG_SENSOR_COUNT; i++)
        if (mask & (UINT64_C(1)<<i)) reverse |= UINT64_C(1)<<(SEG_SENSOR_COUNT-1u-i);
    mask = reverse;
#endif
    return mask;
}
uint8_t can_proto_cycle_diagnostic(void) { return fast_cycle_flags & CAN_FAST_DIAGNOSTIC; }


uint32_t can_proto_timing_cycles(void) { return DWT->CYCCNT; }
uint32_t can_proto_timing_elapsed(uint32_t start)
{
    return (DWT->CYCCNT - start) / (SystemCoreClock / 1000000u);
}

#if MCU_IS_MASTER
static CanCycleTiming cycle_timing;
static uint32_t timing_origin;
static uint32_t timing_previous_sync;
static uint8_t timing_have_previous;
static uint32_t fast_last_diagnostic;
static uint8_t fast_have_diagnostic;
static CanBoardDiagnostic board_diagnostic;
const CanBoardDiagnostic *can_proto_get_board_diagnostic(void) { return &board_diagnostic; }
uint16_t *can_proto_local_diagnostic_buffer(void)
{
    return can_proto_board_diagnostic_requested() ? board_diagnostic.before : 0;
}
void can_proto_capture_board_diagnostic(const uint16_t *before, const uint16_t *after)
{
    if (!can_proto_board_diagnostic_requested()) return;
    if (before != board_diagnostic.before)
        memcpy(board_diagnostic.before, before, SEG_SENSOR_COUNT*2u);
    memcpy(board_diagnostic.after, after, SEG_SENSOR_COUNT*2u);
    board_diagnostic.mask = diagnostic_wire_mask();
    board_diagnostic.mode = bsp_sensor_get_scan_meta()[2];
    board_diagnostic.fragments = 0x3Fu;
}

uint32_t can_proto_timing_get_origin(void) { return timing_origin; }
void can_proto_timing_mark(uint8_t stage)
{
    if (stage < CAN_TIMING_STAGES)
        cycle_timing.stage_us[stage] = can_proto_timing_elapsed(timing_origin);
}
void can_proto_timing_fine_mark(uint8_t stage)
{
    if (stage < CAN_TIMING_FINE_STAGES)
        cycle_timing.fine_us[stage] = can_proto_timing_elapsed(timing_origin);
}
void can_proto_timing_local_detail(uint32_t mirror_us)
{
    if (MY_SEGMENT >= 2u) return;
    memcpy(cycle_timing.board_phase_us[MY_EDGE][MY_SEGMENT],
           bsp_sensor_get_phase_us(), 5u * sizeof(uint32_t));
    memcpy(cycle_timing.scan_meta[MY_EDGE][MY_SEGMENT], bsp_sensor_get_scan_meta(), 4u);
    cycle_timing.board_phase_us[MY_EDGE][MY_SEGMENT][5] = mirror_us;
}
const CanCycleTiming *can_proto_get_timing(void) { return &cycle_timing; }
void can_proto_timing_pack_done(uint32_t start)
{
    cycle_timing.previous_pack_us = can_proto_timing_elapsed(start);
}
#endif

// 返回 <= n 的最大合法分帧传感器数（对应 FDCAN 合法字节数）
// FDCAN DLC 合法字节数: 0..8, 12, 16, 20, 24, 32, 48, 64
#if MCU_IS_MASTER || !LOW_LATENCY_ENABLE
static uint16_t valid_chunk(uint16_t n)
{
    uint16_t bytes = n * 2;
    if (bytes >= 64) return 32;
    if (bytes >= 48) return 24;
    if (bytes >= 32) return 16;
    if (bytes >= 24) return 12;
    if (bytes >= 20) return 10;
    if (bytes >= 16) return 8;
    if (bytes >= 12) return 6;
    if (bytes >= 8)  return 4;
    if (bytes >= 6)  return 3;
    if (bytes >= 4)  return 2;
    if (bytes >= 2)  return 1;
    return 0;
}
#endif

extern UART_HandleTypeDef huart2;
#if MCU_IS_MASTER

// 第 frame 帧在段内的起始数据下标（按发送端相同的分帧规则推算，与到达顺序无关）
// count = 该段数据槽数(含 SENSOR_UNIT)，混合板时逐段不同
static uint16_t frame_start(uint8_t frame, uint16_t count)
{
    uint16_t off = 0;
    while (frame--) {
        uint16_t rem = (count > off) ? (count - off) : 0;
        if (rem > SENSORS_PER_FRAME) rem = SENSORS_PER_FRAME;
        off += valid_chunk(rem);
    }
    return off;
}

// 本段一共分几帧
static uint8_t frame_total(uint16_t count)
{
    uint16_t off = 0;
    uint8_t n = 0;
    while (off < count && n < 8) {
        uint16_t rem = count - off;
        if (rem > SENSORS_PER_FRAME) rem = SENSORS_PER_FRAME;
        off += valid_chunk(rem);
        n++;
    }
    return n;
}

/* Store edge data densely.  The old [8][512] layout reserved 8 KiB per
 * layer although this product has only 648 points.  Diagnostic mode needs
 * two layers, so the sparse layout needlessly consumed 16 KiB of 32 KiB RAM. */
static uint16_t raw[FRAME_RAW_BYTES_MAX / sizeof(uint16_t)];
static volatile uint8_t seg_frames[EDGE_COUNT][MAX_SEG];
static uint8_t fast_frag_total[EDGE_COUNT][MAX_SEG];
static uint64_t fast_sample_seen[EDGE_COUNT][MAX_SEG];
static volatile uint8_t edge_ready[EDGE_COUNT];
static uint8_t  edge_seen = 0;   /* 曾收到过帧的边(BIT 掩码) */
static uint8_t  seg_seen[EDGE_COUNT][MAX_SEG];   /* 曾收到过帧的段(按段等待用) */
static volatile uint8_t cycle_edge_seen = 0; /* 本轮同步后实际收到的边 */
static volatile uint8_t cycle_edge_complete = 0; /* 本轮所有段/分帧完整的边 */
static volatile uint8_t cycle_accepting = 0;
/* 可由调试器在线读取，通信问题不再与无光状态混为一谈。 */
volatile uint32_t can_proto_rx_edge_frames[EDGE_COUNT];
volatile uint32_t can_proto_bad_edge_frames[EDGE_COUNT];
volatile uint32_t can_proto_late_frames;
volatile uint32_t can_proto_sync_failures;

static void reset_cycle(void)
{
    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        edge_ready[e] = 0;
        for (uint8_t s = 0; s < MAX_SEG; s++) seg_frames[e][s] = 0;
    }
    cycle_edge_seen = 0;
    cycle_edge_complete = 0;
    memset(fast_frag_total, 0, sizeof(fast_frag_total));
    memset(fast_sample_seen, 0, sizeof(fast_sample_seen));
#if LOW_LATENCY_ENABLE
    memset(raw, 0, sizeof(raw));
#endif
}

static uint16_t edge_base(uint8_t edge)
{
    uint16_t base = 0;
    for (uint8_t e = 0; e < edge && e < EDGE_COUNT; e++) {
        base = (uint16_t)(base + board_edge_data_count(e));
    }
    return base;
}

static void check_edge_complete(uint8_t edge)
{
    uint8_t all = 1;
    for (uint8_t s = 0; s < board_edge_seg_total(edge); s++) {
        uint8_t total = LOW_LATENCY_ENABLE ? fast_frag_total[edge][s] : frame_total(board_seg_data_count(edge, s));
        if (!total) { all = 0; break; }
        uint8_t mask = (uint8_t)((1u << total) - 1u);
        if (seg_frames[edge][s] != mask) { all = 0; break; }
    }
    if (all) {
        edge_ready[edge] = 1;
        cycle_edge_complete |= (uint8_t)(1u << edge);
    }
}

#if LOW_LATENCY_ENABLE
static void fast_receive(uint32_t id, const uint8_t *data, uint8_t len)
{
    if (id == CAN_ID_SYNC || id == CAN_DIAG_REQUEST_ID) return;
    /* Side channel cannot set product edge-ready bits or write product data. */
    if (board_diagnostic.requested &&
        id == (((uint32_t)board_diagnostic.edge<<7) |
               ((uint32_t)board_diagnostic.segment<<4) | 14u)) {
        uint16_t seq; uint64_t mask;
        if (!cycle_accepting || len != 64u || data[0] != CAN_DIAG_MAGIC || data[1] != 1u) return;
        memcpy(&seq, data+2, 2); memcpy(&mask, data+8, 8);
        uint8_t layer=data[4], start=data[5], n=board_diagnostic.count;
        if (seq != fast_cycle || data[6] != n || layer > 1u || start >= n ||
            start%24u || (data[7]&~15u) || (mask>>n)) return;
        if (board_diagnostic.fragments &&
            (board_diagnostic.mask != mask || board_diagnostic.mode != data[7])) return;
        board_diagnostic.mask=mask; board_diagnostic.mode=data[7];
        uint8_t count = n-start; if (count>24u) count=24u;
        uint16_t *dst=layer ? board_diagnostic.after : board_diagnostic.before;
        memcpy(dst+start, data+16, count*2u);
        board_diagnostic.fragments |= (uint8_t)(1u<<(layer*3u+start/24u));
        return;
    }
    uint8_t e = CAN_ID_GET_EDGE(id), s = CAN_ID_GET_SEG(id), f = CAN_ID_GET_FRAME(id);
    if (e >= EDGE_COUNT || s >= board_edge_seg_total(e) || s >= 2u) return;
    can_proto_rx_edge_frames[e]++;
    if (!cycle_accepting) { can_proto_late_frames++; return; }
    uint16_t seq;
    if (!(id & 0x400u)) { can_proto_bad_edge_frames[e]++; return; }
    if (f == 15u) {
        if (len != 32u || data[0] != CAN_ACQ_TIMING_MAGIC || data[1] != CAN_FAST_VERSION) return;
        memcpy(&seq, &data[2], 2);
        if (seq != fast_cycle || data[4] != board_seg_sensors(e,s)) return;
        memcpy(&cycle_timing.acquire_us[e][s], &data[8], 4);
        for (uint8_t k = 0; k < 5u; k++) {
            uint16_t us; memcpy(&us, &data[16u+2u*k], 2);
            cycle_timing.board_phase_us[e][s][k] = us == UINT16_MAX ? UINT32_MAX : us;
        }
        memcpy(&cycle_timing.board_phase_us[e][s][5], &data[12], 4);
        return;
    }
    uint16_t *dest = &raw[edge_base(e)+board_seg_prefix(e,s)];
    if (len < 16u) { can_proto_bad_edge_frames[e]++; return; }
    memcpy(&seq, &data[2], 2);
    if (seq != fast_cycle) { can_proto_late_frames++; return; }
    uint64_t mask; memcpy(&mask, &data[8], 8);
    /* Repeated packets may be ignored. Overlapping fragments or changing
     * metadata can never combine into a valid strip. */
    if (f < 8u && (seg_frames[e][s] & (1u << f))) return;
    if ((fast_frag_total[e][s] &&
         (fast_frag_total[e][s] != data[6] ||
          cycle_timing.scan_meta[e][s][0] != data[5] ||
          cycle_timing.scan_meta[e][s][2] != data[1])) ||
        (fast_sample_seen[e][s] & mask) ||
        __builtin_popcountll(fast_sample_seen[e][s] | mask) > data[5]) {
        can_proto_bad_edge_frames[e]++; return;
    }
    uint8_t total = fast_wave_decode(data, len, fast_cycle,
                                    (uint8_t)board_seg_data_count(e,s), f, dest);
    if (!total) { can_proto_bad_edge_frames[e]++; return; }
    fast_sample_seen[e][s] |= mask;
    fast_frag_total[e][s] = total;
    cycle_timing.scan_meta[e][s][0] = data[5];
    cycle_timing.scan_meta[e][s][1] = (data[1] & FAST_SCAN_LONG) ? DEMOD_ADAPT_CYCLES : FAST_DEMOD_CYCLES;
    cycle_timing.scan_meta[e][s][2] = data[1];
    edge_seen |= (uint8_t)(1u << e); cycle_edge_seen |= (uint8_t)(1u << e);
    seg_seen[e][s] = 1;
    if (cycle_timing.first_us[e][s] == UINT32_MAX)
        cycle_timing.first_us[e][s] = can_proto_timing_elapsed(timing_origin);
    seg_frames[e][s] |= (uint8_t)(1u << f);
    if (seg_frames[e][s] == (uint8_t)((1u << total)-1u)) {
        cycle_timing.complete_us[e][s] = can_proto_timing_elapsed(timing_origin);
        check_edge_complete(e);
    }
}
#endif

static void can_rx_handler(uint32_t can_id, uint8_t *data, uint8_t len)
{
#if LOW_LATENCY_ENABLE
    fast_receive(can_id, data, len);
    return;
#endif
    if (can_id == CAN_ID_SYNC) return;   // 忽略同步帧

    uint8_t edge  = CAN_ID_GET_EDGE(can_id);
    uint8_t seg   = CAN_ID_GET_SEG(can_id);
    uint8_t frame = CAN_ID_GET_FRAME(can_id);
    if (edge >= EDGE_COUNT || seg >= board_edge_seg_total(edge)) return;
    can_proto_rx_edge_frames[edge]++;
    if (!cycle_accepting) { can_proto_late_frames++; return; }
    if (can_id & 0x400u) {
        if (frame == 15u && seg < 2u &&
            ((len == 8u && data[1] == 1u) || (len == 32u && data[1] == 2u)) &&
            data[0] == CAN_ACQ_TIMING_MAGIC &&
            data[2] == board_seg_sensors(edge, seg) && data[3] == 0u) {
            uint32_t duration;
            memcpy(&duration, &data[4], 4);
            if (duration > 0u && duration < 1000000u) {
                cycle_timing.acquire_us[edge][seg] = duration;
                if (len == 32u)
                    memcpy(cycle_timing.board_phase_us[edge][seg], &data[8], 24u);
            }
        } else can_proto_bad_edge_frames[edge]++;
        return;
    }

    uint16_t scount = board_seg_data_count(edge, seg);   // 该段数据槽数(混合板逐段不同)
    if (frame >= frame_total(scount)) { can_proto_bad_edge_frames[edge]++; return; }
    uint16_t start = frame_start(frame, scount);
    uint16_t remaining = scount - start;
    if (remaining > SENSORS_PER_FRAME) remaining = SENSORS_PER_FRAME;
    uint16_t expected_bytes = 2u * valid_chunk(remaining);
    if (len != expected_bytes) { can_proto_bad_edge_frames[edge]++; return; }

    uint16_t base = 0;
    for (uint8_t s = 0; s < seg; s++) base = (uint16_t)(base + board_seg_data_count(edge, s));

    // 按帧号定位（与到达顺序无关），不会跨周期整块对调
    uint16_t offset = (uint16_t)(base + start);
    if (offset + len / 2 > base + scount) return;

    edge_seen |= (uint8_t)(1u << edge);
    cycle_edge_seen |= (uint8_t)(1u << edge);
    seg_seen[edge][seg] = 1;

    uint16_t storage_offset = (uint16_t)(edge_base(edge) + offset);
    memcpy(&raw[storage_offset], data, len);
    if (seg < 2u && cycle_timing.first_us[edge][seg] == UINT32_MAX)
        cycle_timing.first_us[edge][seg] = can_proto_timing_elapsed(timing_origin);
    seg_frames[edge][seg] |= (uint8_t)(1u << frame);

    uint8_t mask = (uint8_t)((1u << frame_total(scount)) - 1u);
    if (seg_frames[edge][seg] == mask) {
        if (seg < 2u && cycle_timing.complete_us[edge][seg] == UINT32_MAX)
            cycle_timing.complete_us[edge][seg] = can_proto_timing_elapsed(timing_origin);
        check_edge_complete(edge);
    }
}

void can_proto_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    memset(&cycle_timing, 0, sizeof(cycle_timing));
    timing_have_previous = 0;
    reset_cycle();
    memset(raw, 0, sizeof(raw));
    memset(seg_seen, 0, sizeof(seg_seen));
    edge_seen = 0;
    cycle_edge_seen = 0;
    cycle_edge_complete = 0;
    cycle_accepting = 0;
    for (uint8_t e = 0; e < EDGE_COUNT; e++) {
        can_proto_rx_edge_frames[e] = 0;
        can_proto_bad_edge_frames[e] = 0;
    }
    can_proto_late_frames = 0;
    can_proto_sync_failures = 0;
    bsp_can_init();
    bsp_can_register_rx_callback(can_rx_handler);
}

// 主机广播同步帧：从机收到后开始采集并上传（时序对齐的关键）
void can_proto_send_sync(void)
{
    uint8_t sync_payload = CAN_SYNC_MAGIC;
#if LOW_LATENCY_ENABLE
    uint8_t sync_fast[8] = {CAN_SYNC_MAGIC, CAN_FAST_VERSION};
    fast_cycle++;
    fast_cycle_flags = 0;
    uint32_t tick = HAL_GetTick();
    if (!fast_have_diagnostic || tick-fast_last_diagnostic >= DIAGNOSTIC_PERIOD_MS) {
        fast_cycle_flags |= CAN_FAST_DIAGNOSTIC;
        fast_last_diagnostic = tick; fast_have_diagnostic = 1;
    }
    if (runtime_params_get()->calibration_state == 1u)
        fast_cycle_flags |= CAN_FAST_FULL_SCAN;
    memcpy(&sync_fast[2], &fast_cycle, 2); sync_fast[4] = fast_cycle_flags;
    bsp_sensor_set_full_scan(fast_cycle_flags & CAN_FAST_FULL_SCAN);
    bsp_can_abort_pending();
#endif
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memset(&board_diagnostic, 0, sizeof(board_diagnostic));
    diagnostic_target_edge = 0xFFu;
    if ((fast_cycle_flags & CAN_FAST_DIAGNOSTIC) &&
        runtime_params_diagnostic_target(&diagnostic_target_edge, &diagnostic_target_segment)) {
        diagnostic_request_cycle = fast_cycle;
        board_diagnostic.edge=diagnostic_target_edge;
        board_diagnostic.segment=diagnostic_target_segment;
        board_diagnostic.count=(uint8_t)board_seg_sensors(diagnostic_target_edge, diagnostic_target_segment);
        board_diagnostic.cycle=fast_cycle; board_diagnostic.requested=1u;
    }
    reset_cycle();
    uint32_t now = DWT->CYCCNT;
    cycle_timing.period_us = timing_have_previous
        ? (now - timing_previous_sync) / (SystemCoreClock / 1000000u) : 0;
    timing_previous_sync = timing_origin = now;
    timing_have_previous = 1;
    memset(cycle_timing.stage_us, 0, sizeof(cycle_timing.stage_us));
    memset(cycle_timing.first_us, 0xFF, sizeof(cycle_timing.first_us));
    memset(cycle_timing.complete_us, 0xFF, sizeof(cycle_timing.complete_us));
    memset(cycle_timing.acquire_us, 0xFF, sizeof(cycle_timing.acquire_us));
    memset(cycle_timing.board_phase_us, 0xFF, sizeof(cycle_timing.board_phase_us));
    memset(cycle_timing.fine_us, 0, sizeof(cycle_timing.fine_us));
    cycle_timing.local_scan_us = 0;
    memset(cycle_timing.scan_meta, 0, sizeof(cycle_timing.scan_meta));
    cycle_accepting = 1;
    if (!primask) __enable_irq();

#if LOW_LATENCY_ENABLE
    (void)sync_payload;
    if (board_diagnostic.requested && diagnostic_target_edge != MY_EDGE) {
        uint8_t request[8]={CAN_DIAG_MAGIC,1u,0,0,diagnostic_target_edge,diagnostic_target_segment,0,0};
        memcpy(request+2, &fast_cycle, 2);
        /* Both requests are queued after abort_pending. CAN FIFO preserves order. */
        (void)bsp_can_send(CAN_DIAG_REQUEST_ID, request, 8u);
    } else if (board_diagnostic.requested && diagnostic_target_segment != MY_SEGMENT) {
        uint8_t request[8]={CAN_DIAG_MAGIC,1u,0,0,diagnostic_target_edge,diagnostic_target_segment,0,0};
        memcpy(request+2, &fast_cycle, 2);
        (void)bsp_can_send(CAN_DIAG_REQUEST_ID, request, 8u);
    }
    if (!bsp_can_send(CAN_ID_SYNC, sync_fast, sizeof(sync_fast)))
#else
    if (!bsp_can_send(CAN_ID_SYNC, &sync_payload, sizeof(sync_payload)))
#endif
        can_proto_sync_failures++;
}

// 主机本地采集完成后，标记自己那一段已就绪
void can_proto_mark_local_ready(void)
{
    if (MY_SEGMENT >= board_edge_seg_total(MY_EDGE)) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    edge_seen |= (uint8_t)(1u << MY_EDGE);
    cycle_edge_seen |= (uint8_t)(1u << MY_EDGE);
    seg_seen[MY_EDGE][MY_SEGMENT] = 1;
#if LOW_LATENCY_ENABLE
    fast_frag_total[MY_EDGE][MY_SEGMENT] = frame_total(MY_SENSOR_COUNT);
#endif
    seg_frames[MY_EDGE][MY_SEGMENT] = (uint8_t)((1u << frame_total(MY_SENSOR_COUNT)) - 1u);
    if (MY_SEGMENT < 2u) {
        cycle_timing.first_us[MY_EDGE][MY_SEGMENT] = cycle_timing.stage_us[1];
        cycle_timing.complete_us[MY_EDGE][MY_SEGMENT] = can_proto_timing_elapsed(timing_origin);
    }
    cycle_timing.local_scan_us = cycle_timing.stage_us[2] - cycle_timing.stage_us[1];
    if (MY_SEGMENT < 2u)
        cycle_timing.acquire_us[MY_EDGE][MY_SEGMENT] = cycle_timing.local_scan_us;
    check_edge_complete(MY_EDGE);
    if (!primask) __enable_irq();
}

uint8_t can_proto_wait_all_edges(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (1) {
        bsp_uart_service();
        bsp_can_service();
        uint8_t all = 1;
#if CAN_WAIT_MODE == 2 && !LOW_LATENCY_ENABLE
        /* 按段等待: 只要求"见过面"的段收到完整帧; 未接的段不等待 */
        for (int i = 0; i < EDGE_COUNT && all; i++) {
            for (int s = 0; s < board_edge_seg_total(i); s++) {
                if (!seg_seen[i][s]) continue;
                uint8_t mask = (uint8_t)((1u << frame_total(board_seg_data_count(i, s))) - 1u);
                if (seg_frames[i][s] != mask) { all = 0; break; }
            }
        }
        /* Do not return immediately after the local acquisition.  Remote
           boards acquire in parallel and need a short discovery/drain window;
           without it their first frames can remain in/overflow the RX FIFO,
           so some connected edges are never added to seg_seen. */
        if (HAL_GetTick() - t0 < CAN_DISCOVERY_GRACE_MS) all = 0;
#elif CAN_WAIT_MODE == 1 && !LOW_LATENCY_ENABLE
        for (int i = 0; i < EDGE_COUNT; i++)
            if ((edge_seen & (1u << i)) && !edge_ready[i]) { all = 0; break; }
#else
        for (int i = 0; i < EDGE_COUNT; i++)
            if (!edge_ready[i]) { all = 0; break; }
#endif
#if LOW_LATENCY_ENABLE
        uint32_t deadline = (fast_cycle_flags & CAN_FAST_FULL_SCAN) ?
                             FAST_FULL_TIMEOUT_US : FAST_CYCLE_TIMEOUT_US;
        uint8_t timed_out = can_proto_timing_elapsed(timing_origin) >= deadline;
        (void)t0; (void)timeout_ms;
#else
        uint8_t timed_out = HAL_GetTick() - t0 > timeout_ms;
#endif
        /* Optional diagnostics may wait only inside the existing cycle deadline.
           Old slaves simply time out here; their normal data remains usable. */
        if (board_diagnostic.requested && board_diagnostic.fragments != 0x3Fu) all=0;
        if (all || timed_out) {
            /* Freeze this cycle before computing. In low-latency mode the
             * packet sequence also rejects late data after the next sync. */
            uint32_t primask = __get_PRIMASK();
            __disable_irq();
            cycle_accepting = 0;
            if (!primask) __enable_irq();
            return all;
        }
    }
}

uint16_t* can_proto_get_edge_data(uint8_t edge)
{
    return (edge < EDGE_COUNT) ? &raw[edge_base(edge)] : raw;
}

uint32_t can_proto_get_seen_mask(void)
{
    uint32_t m = 0;
    for (int i = 0; i < EDGE_COUNT; i++)
        for (int s = 0; s < board_edge_seg_total(i); s++)
            if (seg_seen[i][s]) m |= (1u << (i * 4 + s));
    return m;
}

uint8_t can_proto_get_cycle_edge_mask(void)
{
    /* UI and snapshot consumers need complete edges, not merely one CAN
       fragment.  This prevents a partial/stale strip from looking valid. */
    return cycle_edge_complete;
}

#endif

#if !MCU_IS_MASTER

static volatile uint32_t sync_count = 0;
static uint32_t sync_consumed = 0;
static volatile uint16_t received_cycle;
static volatile uint8_t received_flags;

static void sync_rx_handler(uint32_t can_id, uint8_t *data, uint8_t len)
{
    if (can_id == CAN_DIAG_REQUEST_ID) {
        if (len==8u && data[0]==CAN_DIAG_MAGIC && data[1]==1u &&
            data[4]==MY_EDGE && data[5]==MY_SEGMENT && !data[6] && !data[7]) {
            memcpy(&diagnostic_request_cycle, data+2, 2);
            diagnostic_target_edge=MY_EDGE; diagnostic_target_segment=MY_SEGMENT;
        }
        return;
    }
    if (can_id != CAN_ID_SYNC || len < 1 || data[0] != CAN_SYNC_MAGIC) return;
#if LOW_LATENCY_ENABLE
    if (len != 8u || data[1] != CAN_FAST_VERSION || (data[4] & ~3u) || data[5] || data[6] || data[7]) return;
    uint16_t seq; memcpy(&seq, &data[2], 2);
    if (sync_count && seq == received_cycle) return;
    received_cycle = seq; received_flags = data[4];
#endif
    __DMB();
    sync_count++;
}

void can_proto_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    sync_count = 0;
    sync_consumed = 0;
    bsp_can_init();
    bsp_can_register_rx_callback(sync_rx_handler);
}

// 等主机的同步帧（超时应大于主机一轮周期）
uint8_t can_proto_wait_sync(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    while (sync_count == sync_consumed) {
        bsp_can_service();
        if (HAL_GetTick() - t0 > timeout_ms) return 0;
    }

    /* 同步可能在上一轮采集/发送期间已经到达。不要在等待入口清标志，
       而是消费最新计数和对应轮次，避免整轮采集被跳过。 */
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    sync_consumed = sync_count;
#if LOW_LATENCY_ENABLE
    fast_cycle = received_cycle; fast_cycle_flags = received_flags;
#endif
    if (!primask) __enable_irq();
#if LOW_LATENCY_ENABLE
    bsp_can_abort_pending();
    bsp_sensor_set_full_scan(fast_cycle_flags & CAN_FAST_FULL_SCAN);
#endif
    return 1;
}

// 上传本段数据：分帧背靠背发送（不插延时！），等 TX FIFO 空位带超时保护
#if !LOW_LATENCY_ENABLE
static void send_processed(uint16_t *buf, uint16_t count)
{
    uint16_t offset = 0;
    uint8_t frame = 0;
    while (offset < count && frame < MAX_FRAME) {
        uint16_t chunk = count - offset;
        if (chunk > SENSORS_PER_FRAME) chunk = SENSORS_PER_FRAME;
        chunk = valid_chunk(chunk);
        if (chunk == 0) break;
        uint8_t byte_count = chunk * sizeof(uint16_t);

        uint32_t t0 = HAL_GetTick();
        uint8_t queued = 0;
        while (HAL_GetTick() - t0 <= SLAVE_TX_TIMEOUT_MS) {
            if (bsp_can_tx_free() &&
                bsp_can_send(CAN_DATA_ID(frame),
                             (uint8_t *)&buf[offset], byte_count)) {
                queued = 1;
                break;
            }
        }
        if (!queued) return;
        offset += chunk;
        frame++;
    }
}

#endif

void can_proto_send_acquire_time(uint32_t acquire_us, uint32_t mirror_us)
{
    uint8_t payload[32] = { CAN_ACQ_TIMING_MAGIC, 2u, SEG_SENSOR_COUNT, 0u };
#if LOW_LATENCY_ENABLE
    if (!(fast_cycle_flags & CAN_FAST_DIAGNOSTIC)) return;
    const uint8_t *meta = bsp_sensor_get_scan_meta();
    payload[1] = CAN_FAST_VERSION; memcpy(&payload[2], &fast_cycle, 2);
    payload[4] = SEG_SENSOR_COUNT; payload[5] = meta[0];
    payload[6] = meta[1]; payload[7] = meta[2];
    memcpy(&payload[8], &acquire_us, 4); memcpy(&payload[12], &mirror_us, 4);
    const uint32_t *phases = bsp_sensor_get_phase_us();
    for (uint8_t k = 0; k < 5u; k++) {
        uint16_t us = phases[k] > 65534u ? 65535u : (uint16_t)phases[k];
        memcpy(&payload[16u+2u*k], &us, 2);
    }
#else
    memcpy(&payload[4], &acquire_us, 4);
    memcpy(&payload[8], bsp_sensor_get_phase_us(), 20u);
    memcpy(&payload[28], &mirror_us, 4u);
#endif
    uint32_t t0 = HAL_GetTick();
    while (HAL_GetTick() - t0 <= SLAVE_TX_TIMEOUT_MS) {
        if (bsp_can_tx_free() && bsp_can_send(CAN_ACQ_TIMING_ID, payload, sizeof(payload)))
            return;
    }
    /* A missing timing packet must not suppress the waveform. */
}

void can_proto_capture_board_diagnostic(const uint16_t *before, const uint16_t *after)
{
#if LOW_LATENCY_ENABLE
    if (!can_proto_board_diagnostic_requested()) return;
    uint8_t packet[64]; uint64_t mask=diagnostic_wire_mask();
    uint32_t start=can_proto_timing_cycles();
    for (uint8_t layer=0; layer<2u; layer++) {
        const uint16_t *src=layer ? after : before;
        for (uint8_t offset=0; offset<SEG_SENSOR_COUNT; offset+=24u) {
            memset(packet, 0, sizeof(packet));
            packet[0]=CAN_DIAG_MAGIC; packet[1]=1u;
            memcpy(packet+2, &fast_cycle, 2);
            packet[4]=layer; packet[5]=offset; packet[6]=SEG_SENSOR_COUNT;
            packet[7]=bsp_sensor_get_scan_meta()[2]; memcpy(packet+8, &mask, 8);
            uint8_t n=SEG_SENSOR_COUNT-offset; if(n>24u)n=24u;
            memcpy(packet+16, src+offset, n*2u);
            while (!bsp_can_tx_free() || !bsp_can_send(CAN_DATA_ID(14), packet, 64u)) {
                if (can_proto_timing_elapsed(start)>=2000u) return;
            }
        }
    }
#else
    (void)before; (void)after;
#endif
}

void can_proto_send_data(uint16_t *buf, uint16_t count)
{
#if LOW_LATENCY_ENABLE
    if (count > 64u) return;
    uint8_t packet[64];
    const uint8_t *meta = bsp_sensor_get_scan_meta();
    for (uint8_t f = 0; f < 8u; f++) {
        uint8_t len = fast_wave_encode(buf, (uint8_t)count, fast_cycle, f, meta[2], meta[0], packet);
        if (!len) break;
        uint32_t start = can_proto_timing_cycles();
        while (!bsp_can_tx_free() || !bsp_can_send(CAN_FAST_DATA_ID(f), packet, len)) {
            if (can_proto_timing_elapsed(start) >= FAST_CYCLE_TIMEOUT_US) return;
        }
    }
#else
    send_processed(buf, count);
#endif
}

#endif
