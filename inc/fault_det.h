/* fault_det.h – Open / Short / Stuck fault detector
 *
 * Rules:
 *  - counts <= 5    on 3 consecutive samples → FAULT_SHORT
 *  - counts >= 4090 on 3 consecutive samples → FAULT_OPEN
 *  - same in-range value on 300 consecutive samples → FAULT_STUCK
 *    (an out-of-range sample breaks the stuck run)
 *  - While any fault is active (or sample is out-of-range), no sample enters the filter.
 *  - A fault clears after 10 consecutive in-range samples; for STUCK, counting
 *    starts at the first changed value. The clearing sample is the first valid
 *    input to the restarted median filter.
 */
#ifndef FAULT_DET_H
#define FAULT_DET_H

#include <stdint.h>
#include <stdbool.h>

#define FAULT_OOR_CONFIRM   3U    /* consecutive OOR samples to confirm OPEN/SHORT */
#define FAULT_STUCK_CONSEC  300U  /* consecutive identical in-range samples -> STUCK */
#define FAULT_CLEAR_CONSEC  10U   /* consecutive in-range samples to clear */
#define ADC_RANGE_LOW       6U    /* inclusive lower bound for in-range      */
#define ADC_RANGE_HIGH      4089U /* inclusive upper bound for in-range      */

typedef enum {
    FAULT_NONE  = 0,
    FAULT_OPEN  = 1,     /* counts >= 4090 for 3 samples — wire break / open */
    FAULT_SHORT = 2,     /* counts <= 5    for 3 samples — short circuit     */
    FAULT_STUCK = 3      /* identical in-range for 300 samples — stuck ADC   */
} fault_type_t;

typedef struct {
    fault_type_t  active;          /* current fault, or FAULT_NONE */
    uint8_t       consec_open;     /* consecutive counts >= 4090 */
    uint8_t       consec_short;    /* consecutive counts <= 5    */
    uint8_t       consec_in_range; /* consecutive good samples while fault active */
    uint16_t      consec_stuck;    /* consecutive identical in-range samples */
    uint16_t      prev_in_range;   /* previous in-range sample value */
    uint16_t      stuck_val;       /* locked value when FAULT_STUCK confirmed */
    bool          has_prev_in_range;
    bool          stuck_changed;   /* true once changed in-range value seen during STUCK */
} fault_det_t;

void         fault_det_init(fault_det_t *fd);
bool         fault_det_is_active(const fault_det_t *fd);
fault_type_t fault_det_active_type(const fault_det_t *fd);
bool         fault_det_in_range(uint16_t counts);

/* Update with one raw adc_counts value.
 * Returns true  if a sensor fault is ACTIVE after this sample
 *         (do NOT pass this sample to the signal-path filter).
 * Returns false if no fault is active (or fault just cleared on this sample —
 *         note: callers must still check fault_det_in_range(counts) before
 *         pushing an unconfirmed out-of-range sample into the median filter).
 * out_just_cleared is set to true when the fault clears on this call. */
bool fault_det_update(fault_det_t *fd, uint16_t counts, bool *out_just_cleared);

/* Helpers for event logging */
const char *fault_det_type_str(fault_type_t ft);

#endif /* FAULT_DET_H */
