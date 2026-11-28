/* median_filter.h – Median-of-5 spike filter on raw ADC counts
 *
 * Maintains a 5-element circular window of the last 5 in-range adc_counts.
 * Not primed until 5 samples have been pushed (median_filter_is_primed()).
 * When a sensor fault clears, call median_filter_reset() so the window
 * starts fresh from the clearing sample.
 *
 * Zero malloc, zero recursion, zero floating-point.
 * Sorting is done on a local stack copy of 5 elements (insertion sort).
 */
#ifndef MEDIAN_FILTER_H
#define MEDIAN_FILTER_H

#include <stdint.h>
#include <stdbool.h>

#define MEDIAN_WIN  5U   /* window length; median = sorted[2] */

typedef struct {
    uint16_t buf[MEDIAN_WIN];   /* circular window                 */
    uint8_t  head;              /* next write slot (0..MEDIAN_WIN-1) */
    uint8_t  count;             /* valid entries so far (0..MEDIAN_WIN) */
} median_filter_t;

/* Initialise (or re-initialise) the filter to empty state */
void median_filter_reset(median_filter_t *mf);

/* Returns true once MEDIAN_WIN in-range samples have been pushed */
bool median_filter_is_primed(const median_filter_t *mf);

/* Push one in-range adc_counts value.
 * Returns true  when the window is primed; *out_median holds the median.
 * Returns false when fewer than MEDIAN_WIN samples exist; *out_median = 0x8000. */
bool median_filter_push(median_filter_t *mf, uint16_t counts, uint16_t *out_median);

#endif /* MEDIAN_FILTER_H */
