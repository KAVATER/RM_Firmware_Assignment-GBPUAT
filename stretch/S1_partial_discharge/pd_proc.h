/* pd_proc.h – Partial-discharge cycle & phase-histogram processor
 *
 * Rules:
 *  - 256 samples per 50 Hz cycle (12,800 S/s), sample 0 at +zero crossing.
 *  - Baseline = 128th smallest sample in the cycle (sorted[127]).
 *  - Pulse = consecutive run of samples strictly > (baseline + 150) within
 *    a single cycle (never crosses cycle boundaries).
 *  - Amplitude = peak - baseline.
 *  - Phase = (position of first maximum in run) * 360 / 256 degrees;
 *    22.5-degree bin index = peak_pos / 16 (0..15).
 *  - Zero float / zero malloc / zero stdio / C99.
 */
#ifndef PD_PROC_H
#define PD_PROC_H

#include <stdint.h>
#include <stdbool.h>

#define PD_CYCLE_SAMPLES     256U
#define PD_BASELINE_INDEX    127U  /* 128th smallest (0-indexed) */
#define PD_THRESHOLD_OFFSET  150U
#define PD_NUM_BINS          16U   /* 16 bins x 22.5 deg = 360 deg */
#define PD_SAMPLES_PER_BIN   16U   /* 256 / 16 = 16 samples/bin    */

typedef struct {
    uint16_t cycle;
    uint16_t baseline;
    uint16_t pulse_count;
    uint16_t max_amp;
    uint16_t mean_amp;
} pd_cycle_features_t;

/* Process one 256-sample cycle, populate *out_feat, and increment bins[0..15]. */
bool pd_process_cycle(const uint16_t samples[PD_CYCLE_SAMPLES],
                      uint16_t cycle_idx,
                      pd_cycle_features_t *out_feat,
                      uint32_t bins[PD_NUM_BINS]);

#endif /* PD_PROC_H */
