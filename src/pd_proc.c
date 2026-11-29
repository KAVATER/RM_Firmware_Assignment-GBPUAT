/* pd_proc.c – Partial-discharge cycle & phase-histogram implementation */
#include "pd_proc.h"
#include <stddef.h>

/* Shell sort 256 uint16_t values in-place (stack-only, zero recursion). */
static void sort_256(uint16_t a[PD_CYCLE_SAMPLES])
{
    static const uint8_t gaps[5] = { 139U, 57U, 23U, 9U, 1U };
    uint8_t g;

    for (g = 0U; g < 5U; g++) {
        uint16_t gap = (uint16_t)gaps[g];
        uint16_t i;
        for (i = gap; i < PD_CYCLE_SAMPLES; i++) {
            uint16_t key = a[i];
            uint16_t j = i;
            while (j >= gap && a[j - gap] > key) {
                a[j] = a[j - gap];
                j = (uint16_t)(j - gap);
            }
            a[j] = key;
        }
    }
}

bool pd_process_cycle(const uint16_t samples[PD_CYCLE_SAMPLES],
                      uint16_t cycle_idx,
                      pd_cycle_features_t *out_feat,
                      uint32_t bins[PD_NUM_BINS])
{
    uint16_t sorted[PD_CYCLE_SAMPLES];
    uint16_t i;
    uint16_t baseline;
    uint32_t thresh;
    uint16_t pulse_count = 0U;
    uint16_t max_amp = 0U;
    uint32_t sum_amp = 0U;

    if (samples == NULL || out_feat == NULL || bins == NULL) {
        return false;
    }

    for (i = 0U; i < PD_CYCLE_SAMPLES; i++) {
        sorted[i] = samples[i];
    }
    sort_256(sorted);

    baseline = sorted[PD_BASELINE_INDEX];
    thresh   = (uint32_t)baseline + PD_THRESHOLD_OFFSET;

    i = 0U;
    while (i < PD_CYCLE_SAMPLES) {
        if ((uint32_t)samples[i] > thresh) {
            uint16_t j = i;
            uint16_t peak = samples[i];
            uint16_t peak_pos = i;
            uint16_t amp;
            uint16_t bin_idx;

            while (j < PD_CYCLE_SAMPLES && (uint32_t)samples[j] > thresh) {
                /* Strict '>' preserves the position of the FIRST maximum */
                if (samples[j] > peak) {
                    peak = samples[j];
                    peak_pos = j;
                }
                j++;
            }

            amp = (uint16_t)(peak - baseline);
            if (amp > max_amp) {
                max_amp = amp;
            }
            sum_amp += (uint32_t)amp;
            pulse_count++;

            bin_idx = (uint16_t)(peak_pos / PD_SAMPLES_PER_BIN);
            if (bin_idx < PD_NUM_BINS) {
                bins[bin_idx]++;
            }

            i = j;
        } else {
            i++;
        }
    }

    out_feat->cycle       = cycle_idx;
    out_feat->baseline    = baseline;
    out_feat->pulse_count = pulse_count;
    out_feat->max_amp     = max_amp;
    out_feat->mean_amp    = (pulse_count > 0U)
                          ? (uint16_t)(sum_amp / (uint32_t)pulse_count)
                          : 0U;
    return true;
}
