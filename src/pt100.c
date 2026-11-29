/* pt100.c - Integer-only PT100 conversion using IEC 60751 */
#include "pt100.h"

#include <stddef.h>

#define PT100_LUT_FIRST_CENTI_C (-5500)
#define PT100_LUT_STEP_CENTI_C  500
#define PT100_ADC_RESISTANCE_SPAN 800000LL
#define PT100_ADC_RESISTANCE_DENOM 4095LL

/* Resistance in 0.0001 ohm units, from -55 C through 160 C in 5 C steps. */
static const int32_t s_resistance_lut[] = {
     783189,  803063,  822902,  842707,  862478,  882217,  901923,  921599,
     941244,  960859,  980444, 1000000, 1019527, 1039025, 1058495, 1077935,
    1097347, 1116729, 1136083, 1155408, 1174704, 1193971, 1213210, 1232419,
    1251600, 1270751, 1289874, 1308968, 1328033, 1347069, 1366077, 1385055,
    1404005, 1422925, 1441817, 1460680, 1479514, 1498319, 1517096, 1535843,
    1554562, 1573251, 1591912, 1610544
};

bool pt100_counts_to_centi_c(uint16_t counts, int32_t *out_centi_c)
{
    const size_t lut_size = sizeof(s_resistance_lut) / sizeof(s_resistance_lut[0]);
    int64_t resistance;
    size_t i;

    if ((out_centi_c == NULL) || (counts > PT100_ADC_MAX_COUNTS)) {
        return false;
    }

    resistance = 800000LL +
        (((int64_t)counts * PT100_ADC_RESISTANCE_SPAN +
          (PT100_ADC_RESISTANCE_DENOM / 2LL)) / PT100_ADC_RESISTANCE_DENOM);

    for (i = 1U; i < lut_size; i++) {
        if (resistance <= s_resistance_lut[i]) {
            const int64_t lower_resistance = s_resistance_lut[i - 1U];
            const int64_t resistance_span =
                (int64_t)s_resistance_lut[i] - lower_resistance;
            const int64_t resistance_offset = resistance - lower_resistance;
            const int64_t temperature_offset =
                (resistance_offset * PT100_LUT_STEP_CENTI_C +
                 (resistance_span / 2LL)) / resistance_span;

            *out_centi_c = PT100_LUT_FIRST_CENTI_C +
                (int32_t)((i - 1U) * PT100_LUT_STEP_CENTI_C) +
                (int32_t)temperature_offset;
            return true;
        }
    }

    return false;
}
