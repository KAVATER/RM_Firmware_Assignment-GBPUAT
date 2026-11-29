# Stretch S1: Partial-Discharge Channel (`data/pd_capture.csv`)

Standalone integer-only C99 processor for the 100-cycle partial-discharge pulse dataset (`12,800` S/s, `256` samples per 50 Hz cycle).

## Files

- `pd_proc.h` / `pd_proc.c` — Zero-float, zero-malloc, zero-recursion pulse detector and 16-bin (`22.5°`) PRPD histogram accumulator (baseline = `sorted[127]`, pulse threshold `> baseline + 150`, phase at first maximum in each run)
- `pd_cli.c` — Host CSV runner reading `data/pd_capture.csv`
- `pd_features.csv` — Per-cycle baseline, `pulse_count`, `max_amp`, and integer-floor `mean_amp` (`0` when no pulses)
- `pd_histogram.csv` — Phase histogram across bins `0..15`

## Build, Run & Test

From the repository root:

```bash
make test   # Runs Unity unit tests including S1 baseline, pulse threshold, tie-break & floor mean
make pd     # Builds ./pd_analyzer and regenerates pd_features.csv and pd_histogram.csv
```

With Clang:

```bash
make HOST_CC=clang pd
```

## Findings

Across the 100 cycles (`280` total detected pulses), the histogram shows two symmetric phase-resolved clusters on the rising slopes of the positive half-cycle (`22.5°–90°`, bins `1–3`, peaking in bin `2` with `69` pulses) and negative half-cycle (`202.5°–270°`, bins `9–11`, peaking in bin `10` with `74` pulses), characteristic of **internal void/cavity partial discharge** in solid insulation. By contrast, the `21` pulses in **bin `6` (`135.0°`, cycle `19` and consecutively across cycles `60–79`)** are **not discharge at all**: every pulse peaks at exact sample index `96` (`0` phase jitter) with nearly uniform amplitude (`400–526` counts), indicating synchronous external switching / gate-trigger interference, while the `8` isolated single-cycle impulses across bins `4, 5, 7, 8, 12, 13` reflect non-repeating EMI spikes.
