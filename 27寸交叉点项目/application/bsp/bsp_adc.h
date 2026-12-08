// bsp_adc.h
#ifndef BSP_ADC_H
#define BSP_ADC_H

#include <stdint.h>

void bsp_adc_init(void);
uint32_t bsp_adc2_sample_ticks(uint32_t frequency_hz);
uint8_t bsp_adc2_read_window(uint16_t *samples, uint16_t count);
uint16_t bsp_adc1_read(void);
uint16_t bsp_adc2_read(void);

#endif
