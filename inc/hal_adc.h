/* hal_adc.h */
#ifndef HAL_ADC_H
#define HAL_ADC_H

#include <stdint.h>
#include <stdbool.h>

void hal_adc_init(void);
/* Returns true if a fresh 12-bit sample (0..4095) was read into *out_counts */
bool hal_adc_read(uint16_t *out_counts);

#endif /* HAL_ADC_H */