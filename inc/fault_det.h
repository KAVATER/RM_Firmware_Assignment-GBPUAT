/* fault_det.h – Open / Short / Stuck fault detector
 *
 * Rules:
 *  - counts <= 5    → FAULT_SHORT  (wire short or RTD short-circuit)
 *  - counts >= 4090 → FAULT_OPEN   (wire break, RTD disconnected)
 *  - Fault CONFIRMS immediately on first out-of-range sample.
 *  - Fault CLEARS on the 10th consecutive in-range sample;
 *    that clearing sample is the first valid input to the median filter.
 *  - While fault_active, no sample enters the signal-path filter.
 */
#ifndef FAULT_DET_H
#define FAULT_DET_H

#include <stdint.h>
#include <stdbool.h>

#define FAULT_CLEAR_CONSEC  10U   /* consecutive in-range samples to clear */
#define ADC_RANGE_LOW        6U   /* inclusive lower bound for in-range      */
#define ADC_RANGE_HIGH    4089U   /* inclusive upper bound for in-range      */

typedef enum {
    FAULT_NONE  = 0,
    FAULT_OPEN,          /* counts >= 4090 — wire break / RTD open */
    FAULT_SHORT          /* counts <= 5    — short circuit         */
} fault_type_t;

typedef struct {
    fault_type_t  active;          /* current fault, or FAULT_NONE */
    uint8_t       consec_in_range; /* counts consecutive good samples while fault active */
} fault_det_t;

void         fault_det_init(fault_det_t *fd);
bool         fault_det_is_active(const fault_det_t *fd);
fault_type_t fault_det_active_type(const fault_det_t *fd);

/* Update with one raw adc_counts value.
 * Returns true  if a sensor fault is STILL active after this sample
 *         (do NOT pass this sample to the signal-path filter).
 * Returns false if no fault (or fault just cleared on this sample —
 *         this sample IS the first valid filter input).
 * out_just_cleared is set to true when the fault clears on this call. */
bool fault_det_update(fault_det_t *fd, uint16_t counts, bool *out_just_cleared);

/* Helpers for event logging */
const char *fault_det_type_str(fault_type_t ft);

#endif /* FAULT_DET_H */
