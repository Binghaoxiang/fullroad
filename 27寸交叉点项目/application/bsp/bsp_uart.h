// bsp_uart.h
#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include "usart.h"
#include <stdio.h>

void bsp_uart_service(void);
uint8_t bsp_uart_diagnostic_available(void);
uint8_t bsp_uart_submit_diagnostic(const uint8_t *data, uint16_t len, uint32_t sequence);
void bsp_uart_submit_position(const uint8_t *data, uint8_t len, uint32_t sequence,
                              uint32_t sync_cycles, uint8_t flags, uint32_t pack_us);
void bsp_uart_init(void);
void bsp_uart_send(uint8_t *data, uint16_t len);
void bsp_uart_wait_done(uint32_t timeout_ms);
uint8_t bsp_uart_read_byte(uint8_t *value);

typedef struct {
    uint32_t sequence, elapsed_us, flags; /* bit0: completion; bit1: valid position */
    uint32_t pack_us, start_us, tx_us;
} UartOutputTiming;
void bsp_uart_track_frame(uint32_t sequence, uint32_t sync_cycles, uint8_t valid, uint32_t pack_us);
void bsp_uart_get_output_timing(UartOutputTiming *out);

extern UART_HandleTypeDef huart2;

#endif
