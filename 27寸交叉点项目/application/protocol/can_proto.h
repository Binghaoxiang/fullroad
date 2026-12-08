#ifndef CAN_PROTO_H
#define CAN_PROTO_H

#include <stdint.h>
#include "config.h"

// ==================== CAN ID 分配（11 位标准帧）====================
//  同步帧 : 0x7FF（独占；数值大，仲裁优先级低）
//  LOW_LATENCY_ENABLE: [0x5A,3,seq_lo,seq_hi,flags,0,0,0]。
//  旧模式同步载荷为 [0x5A]；新版要求全部板升级，拒绝混用轮次。
//  数据帧 : [保留:1位][边:3位][段:3位][帧号:4位]
//           bit 10   = 0，仅发送处理后的数据
//           bit 9..7 = 边 (0..7)  最多 8 条边
//           bit 6..4 = 段 (0..7)  每条边最多 8 段
//           bit 3..0 = 帧号(0..15) 每段最多 16 帧（32 点/帧 → 512 点）
//  数据位于 0x000..0x3FF。0x7FF 保留为同步帧。
#define CAN_ID_SYNC              0x7FFu
#define CAN_SYNC_MAGIC           0x5Au
#define CAN_FAST_VERSION         3u
#define CAN_FAST_DIAGNOSTIC      1u
#define CAN_FAST_FULL_SCAN       2u
/* New low-latency waveforms: bit10=1, frame0..14; frame15=timing.
 * Every packet carries its sync sequence. Legacy data is deliberately rejected
 * in this mode; all boards must be upgraded together. */
#define CAN_FAST_DATA_ID(frame)  (0x400u | CAN_DATA_ID(frame))
uint8_t can_proto_cycle_diagnostic(void);
/* Optional single-board observation. Separate IDs preserve the v3 sync/data
 * wire format, so unmodified boards keep uploading normally. */
#define CAN_DIAG_REQUEST_ID 0x7FEu
#define CAN_DIAG_MAGIC 0xD9u
#define CAN_DIAG_SAMPLES 58u
typedef struct {
    uint64_t mask;               /* actually sampled, in segment wire order */
    uint16_t before[CAN_DIAG_SAMPLES], after[CAN_DIAG_SAMPLES];
    uint16_t cycle;
    uint8_t edge, segment, count, mode, requested, fragments;
} CanBoardDiagnostic;
uint8_t can_proto_board_diagnostic_requested(void);
void can_proto_capture_board_diagnostic(const uint16_t *before, const uint16_t *after);
#if MCU_IS_MASTER
const CanBoardDiagnostic *can_proto_get_board_diagnostic(void);
uint16_t *can_proto_local_diagnostic_buffer(void);
#endif
#define CAN_DATA_ID(frame) ((((uint32_t)(MY_EDGE)) << 7) | (((uint32_t)(MY_SEGMENT)) << 4) | ((uint32_t)(frame) & 0x0Fu))
#define CAN_ID_GET_EDGE(id)      (((id) >> 7) & 0x07u)
#define CAN_ID_GET_SEG(id)       (((id) >> 4) & 0x07u)
#define CAN_ID_GET_FRAME(id)     ((id) & 0x0Fu)

#define SENSORS_PER_FRAME  32
#define MAX_FRAME          16
/* bit10 + frame15: legacy schema1/2 or low-latency schema3 timing.
 * Schema3 timings are sampled only in the diagnostic cycle, not every report. */
#define CAN_ACQ_TIMING_ID (0x400u | CAN_DATA_ID(15))
#define CAN_ACQ_TIMING_MAGIC 0xC7u
uint32_t can_proto_timing_cycles(void);
uint32_t can_proto_timing_elapsed(uint32_t start);

/* Diagnostic timestamps are relative to this sync, in microseconds.
 * Remote first/complete are MASTER receive-handler observations, not remote
 * acquisition durations. UINT32_MAX denotes absent/incomplete data. */
#define CAN_TIMING_STAGES 9
#define CAN_TIMING_FINE_STAGES 7
#define CAN_BOARD_PHASES 6
typedef struct {
    uint32_t stage_us[CAN_TIMING_STAGES];
    uint32_t period_us, local_scan_us, previous_pack_us;
    uint32_t first_us[EDGE_COUNT][2], complete_us[EDGE_COUNT][2];
    uint32_t acquire_us[EDGE_COUNT][2];
    uint32_t board_phase_us[EDGE_COUNT][2][CAN_BOARD_PHASES];
    uint32_t fine_us[CAN_TIMING_FINE_STAGES];
    uint8_t scan_meta[EDGE_COUNT][2][4]; /* measured count, cycles, mode, reserved */
} CanCycleTiming;

#if MCU_IS_MASTER
void can_proto_timing_mark(uint8_t stage);
void can_proto_timing_fine_mark(uint8_t stage);
void can_proto_timing_local_detail(uint32_t mirror_us);
const CanCycleTiming *can_proto_get_timing(void);
void can_proto_timing_pack_done(uint32_t start);
uint32_t can_proto_timing_get_origin(void);

void can_proto_init(void);
void can_proto_send_sync(void);
uint8_t can_proto_wait_all_edges(uint32_t timeout_ms);
uint16_t* can_proto_get_edge_data(uint8_t edge);
void can_proto_mark_local_ready(void);
uint32_t can_proto_get_seen_mask(void);
uint8_t can_proto_get_cycle_edge_mask(void);

#else

void can_proto_init(void);
uint8_t can_proto_wait_sync(uint32_t timeout_ms);
void can_proto_send_data(uint16_t *buf, uint16_t count);
void can_proto_send_acquire_time(uint32_t acquire_us, uint32_t mirror_us);

#endif

#endif
