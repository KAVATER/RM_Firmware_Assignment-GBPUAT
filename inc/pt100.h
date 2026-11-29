/* pt100.h - Integer-only PT100 conversion using IEC 60751 */
#ifndef PT100_H
#define PT100_H

#include <stdbool.h>
#include <stdint.h>

#define PT100_ADC_MAX_COUNTS 4095U

/* Convert 12-bit ADC counts to centidegrees Celsius.
 * Returns false for a null output pointer or counts outside the 12-bit range.
 * On success, *out_centi_c contains temperature in 0.01 C units. */
bool pt100_counts_to_centi_c(uint16_t counts, int32_t *out_centi_c);

#endif /* PT100_H */
