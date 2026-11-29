/* pd_cli.c – Host runner for data/pd_capture.csv -> pd_features.csv & pd_histogram.csv */
#include "pd_proc.h"

#include <stdio.h>
#include <stdlib.h>

int main(int argc, char **argv)
{
    const char *in_path = (argc > 1 && argv[1][0] != '\0')
                          ? argv[1]
                          : "data/pd_capture.csv";
    FILE *fin;
    FILE *ff;
    FILE *fh;
    char line[128];
    uint16_t cycle_buf[PD_CYCLE_SAMPLES];
    uint32_t bins[PD_NUM_BINS];
    uint16_t sample_idx = 0U;
    uint16_t cycle_idx = 0U;
    uint32_t total_pulses = 0U;
    uint16_t i;

    for (i = 0U; i < PD_NUM_BINS; i++) {
        bins[i] = 0U;
    }

    fin = fopen(in_path, "r");
    if (fin == NULL) {
        fprintf(stderr, "Failed to open %s\n", in_path);
        return 1;
    }

    ff = fopen("stretch/S1_partial_discharge/pd_features.csv", "w");
    fh = fopen("stretch/S1_partial_discharge/pd_histogram.csv", "w");
    if (ff == NULL || fh == NULL) {
        if (ff != NULL) { fclose(ff); }
        if (fh != NULL) { fclose(fh); }
        fclose(fin);
        fprintf(stderr, "Failed to open output CSV files\n");
        return 1;
    }

    fprintf(ff, "cycle,baseline,pulse_count,max_amp,mean_amp\n");
    fprintf(fh, "bin,pulses\n");

    /* Skip CSV header */
    if (fgets(line, (int)sizeof(line), fin) == NULL) {
        fclose(ff);
        fclose(fh);
        fclose(fin);
        return 1;
    }

    while (fgets(line, (int)sizeof(line), fin) != NULL) {
        char *comma = line;
        long val;
        while (*comma != '\0' && *comma != ',') {
            comma++;
        }
        if (*comma != ',') {
            continue;
        }
        val = strtol(comma + 1, NULL, 10);
        if (val < 0L) { val = 0L; }
        if (val > 65535L) { val = 65535L; }

        cycle_buf[sample_idx++] = (uint16_t)val;
        if (sample_idx == PD_CYCLE_SAMPLES) {
            pd_cycle_features_t feat;
            if (pd_process_cycle(cycle_buf, cycle_idx, &feat, bins)) {
                fprintf(ff, "%u,%u,%u,%u,%u\n",
                        (unsigned)feat.cycle,
                        (unsigned)feat.baseline,
                        (unsigned)feat.pulse_count,
                        (unsigned)feat.max_amp,
                        (unsigned)feat.mean_amp);
                total_pulses += feat.pulse_count;
            }
            sample_idx = 0U;
            cycle_idx++;
        }
    }

    for (i = 0U; i < PD_NUM_BINS; i++) {
        fprintf(fh, "%u,%lu\n", (unsigned)i, (unsigned long)bins[i]);
    }

    fclose(fin);
    fclose(ff);
    fclose(fh);

    printf("PD PASS: %u cycles | %lu pulses -> stretch/S1_partial_discharge/{pd_features.csv,pd_histogram.csv}\n",
           (unsigned)cycle_idx, (unsigned long)total_pulses);
    return 0;
}
