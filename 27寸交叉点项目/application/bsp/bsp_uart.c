// bsp_uart.c
#include "bsp_uart.h"
#include <string.h>
#include "config.h"

static volatile uint8_t uart_tx_busy = 0;
static uint8_t uart_rx_byte;
static volatile UartOutputTiming output_timing;
static uint32_t tracked_sync_cycles, tracked_sequence;
static uint8_t tracked_valid;
static uint32_t tracked_pack_us, tracked_tx_cycles;
static volatile uint8_t tracked_armed;

#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
/* DMA owns sched_wire until USART TC. The producer may only change the
 * latest-position mailbox, never the active buffer. No unbounded TX queue. */
static uint8_t sched_wire[UART_DIAG_CHUNK_BYTES + 16u];
static uint8_t pending_position[48];
static uint8_t pending_position_len, pending_flags;
static volatile uint8_t scheduled_kind;
static uint32_t pending_sequence, pending_sync, pending_pack, scheduled_tick;
static const uint8_t * volatile diagnostic_data;
static uint16_t diagnostic_length;
static volatile uint16_t diagnostic_offset;
static uint32_t diagnostic_sequence;

static uint16_t transport_crc(const uint8_t *data, uint16_t len)
{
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
#endif

void bsp_uart_service(void)
{
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (uart_tx_busy) {
        if (HAL_GetTick() - scheduled_tick > 50u) {
            /* TX-only recovery never cancels the command RX interrupt. Drop
             * this diagnostic snapshot; a later snapshot can start fresh. */
            HAL_UART_AbortTransmit(&huart2);
            tracked_armed = uart_tx_busy = scheduled_kind = 0;
            diagnostic_data = NULL;
        } else {
            if (!primask) __enable_irq();
            return;
        }
    }
    uint16_t bytes = 0, chunk = 0;
    uint8_t kind = 0;
    if (pending_position_len) {
        bytes = pending_position_len;
        memcpy(sched_wire, pending_position, bytes);
        kind = 1u;
    } else if (diagnostic_data) {
        chunk = diagnostic_length - diagnostic_offset;
        if (chunk > UART_DIAG_CHUNK_BYTES) chunk = UART_DIAG_CHUNK_BYTES;
        sched_wire[0] = 0xAAu; sched_wire[1] = 0x57u;
        sched_wire[2] = 1u; sched_wire[3] = (uint8_t)chunk;
        memcpy(&sched_wire[4], &diagnostic_sequence, 4);
        uint16_t offset = diagnostic_offset;
        memcpy(&sched_wire[8], &offset, 2);
        memcpy(&sched_wire[10], &diagnostic_length, 2);
        memcpy(&sched_wire[12], diagnostic_data + diagnostic_offset, chunk);
        uint16_t crc = transport_crc(&sched_wire[2], (uint16_t)(10u + chunk));
        memcpy(&sched_wire[12u + chunk], &crc, 2);
        sched_wire[14u + chunk] = 0xFEu; sched_wire[15u + chunk] = 0xFDu;
        bytes = 16u + chunk;
        kind = 2u;
    }
    if (bytes) {
        tracked_tx_cycles = DWT->CYCCNT;
        __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
        HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(&huart2, sched_wire, bytes);
        if (status == HAL_OK) {
            scheduled_kind = kind;
            scheduled_tick = HAL_GetTick();
            uart_tx_busy = 1;
            tracked_armed = (kind == 1u);
            if (kind == 1u) {
                tracked_sync_cycles = pending_sync;
                tracked_sequence = pending_sequence;
                tracked_valid = pending_flags;
                tracked_pack_us = pending_pack;
                pending_position_len = 0;
            } else diagnostic_offset += chunk;
        } else if (status == HAL_BUSY) {
            HAL_UART_AbortTransmit(&huart2);
        }
    }
    if (!primask) __enable_irq();
#endif
}

uint8_t bsp_uart_diagnostic_available(void)
{
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    return diagnostic_data == NULL;
#else
    return 0;
#endif
}

uint8_t bsp_uart_submit_diagnostic(const uint8_t *data, uint16_t len, uint32_t sequence)
{
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    if (!data || !len) return 0;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint8_t accepted = diagnostic_data == NULL;
    if (accepted) {
        diagnostic_length = len; diagnostic_offset = 0;
        diagnostic_sequence = sequence; diagnostic_data = data;
    }
    if (!primask) __enable_irq();
    bsp_uart_service();
    return accepted;
#else
    (void)data; (void)len; (void)sequence;
    return 0;
#endif
}

void bsp_uart_submit_position(const uint8_t *data, uint8_t len, uint32_t sequence,
                              uint32_t sync_cycles, uint8_t flags, uint32_t pack_us)
{
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    if (!data || !len || len > sizeof(pending_position)) return;
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    memcpy(pending_position, data, len);
    pending_sequence = sequence; pending_sync = sync_cycles;
    pending_flags = flags; pending_pack = pack_us; pending_position_len = len;
    if (!primask) __enable_irq();
    bsp_uart_service();
#else
    (void)data; (void)len; (void)sequence; (void)sync_cycles; (void)flags; (void)pack_us;
#endif
}

void bsp_uart_track_frame(uint32_t sequence, uint32_t sync_cycles, uint8_t valid, uint32_t pack_us)
{
    tracked_armed = 0;
    tracked_sync_cycles = sync_cycles;
    tracked_sequence = sequence;
    tracked_valid = valid;
    tracked_pack_us = pack_us;
}

void bsp_uart_get_output_timing(UartOutputTiming *out)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    out->sequence = output_timing.sequence;
    out->elapsed_us = output_timing.elapsed_us;
    out->flags = output_timing.flags;
    out->pack_us = output_timing.pack_us;
    out->start_us = output_timing.start_us;
    out->tx_us = output_timing.tx_us;
    if (!primask) __enable_irq();
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART2) return;
#if MCU_IS_MASTER && DEBUG_UI_STREAM && FAST_POSITION_ENABLE
    if (scheduled_kind) {
        if (scheduled_kind == 2u && diagnostic_offset >= diagnostic_length)
            diagnostic_data = NULL;
        scheduled_kind = 0;
        uart_tx_busy = 0;
    }
#endif
    if (!tracked_armed) return;
    uint32_t now = DWT->CYCCNT;
    output_timing.sequence = tracked_sequence;
    output_timing.elapsed_us = (now - tracked_sync_cycles) / (SystemCoreClock / 1000000u);
    output_timing.flags = 1u | ((tracked_valid & 1u) ? 2u : 0u) | ((tracked_valid & 2u) ? 4u : 0u);
    output_timing.pack_us = tracked_pack_us;
    output_timing.start_us = (tracked_tx_cycles - tracked_sync_cycles) / (SystemCoreClock / 1000000u);
    output_timing.tx_us = (now - tracked_tx_cycles) / (SystemCoreClock / 1000000u);
    tracked_armed = 0;
}
#define UART_RX_RING_SIZE 64u
static volatile uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint8_t uart_rx_head;
static volatile uint8_t uart_rx_tail;

void bsp_uart_init(void)
{
    // CubeMX 已调用 MX_UART4_Init
    uart_rx_head = uart_rx_tail = 0;
    HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART2) {
        uint8_t next = (uint8_t)((uart_rx_head + 1u) % UART_RX_RING_SIZE);
        if (next != uart_rx_tail) {
            uart_rx_ring[uart_rx_head] = uart_rx_byte;
            uart_rx_head = next;
        }
        HAL_UART_Receive_IT(&huart2, &uart_rx_byte, 1);
    }
}

uint8_t bsp_uart_read_byte(uint8_t *value)
{
    if (uart_rx_tail == uart_rx_head) return 0;
    __disable_irq();
    *value = uart_rx_ring[uart_rx_tail];
    uart_rx_tail = (uint8_t)((uart_rx_tail + 1u) % UART_RX_RING_SIZE);
    __enable_irq();
    return 1;
}

void bsp_uart_send(uint8_t *data, uint16_t len)
{
    HAL_StatusTypeDef status;
    tracked_tx_cycles = DWT->CYCCNT;
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
    status = HAL_UART_Transmit_DMA(&huart2, data, len);
    if (status != HAL_OK) {
        /* HAL_UART_AbortTransmit resets TX DMA/gState only; it does not touch
           the active one-byte RX interrupt.  Recover a stale BUSY_TX state
           and retry once instead of silently stopping the diagnostic stream. */
        HAL_UART_AbortTransmit(&huart2);
        __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
        tracked_tx_cycles = DWT->CYCCNT;
        status = HAL_UART_Transmit_DMA(&huart2, data, len);
    }
    uart_tx_busy = (status == HAL_OK) ? 1u : 0u;
    tracked_armed = uart_tx_busy;
}

// 等上一帧 DMA 全部发完（TC = 最后一个停止位已出引脚）。
// 组帧缓冲是静态的、正被 DMA 读，必须在"重建帧"之前调用（防止覆盖在发的帧）。
// 调用点放在每帧"等完从机、组帧之前"：串口在线时间与下一轮同步/采集/等待重叠，
// 帧周期不再叠加固定延时，最终由串口在线时间(57ms)决定 -> ~17 FPS。
void bsp_uart_wait_done(uint32_t timeout_ms)
{
    if (!uart_tx_busy) return;

    uint32_t t0 = HAL_GetTick();
    while (!(USART2->ISR & USART_ISR_TC)) {
        if (HAL_GetTick() - t0 > timeout_ms) break;
    }
    /* Ensure HAL gState and the DMA channel are reusable even if the USART TC
       interrupt was delayed/lost.  TX-only abort leaves RX enabled. */
    HAL_UART_AbortTransmit(&huart2);
    __HAL_UART_CLEAR_FLAG(&huart2, UART_CLEAR_TCF);
    uart_tx_busy = 0;
}
