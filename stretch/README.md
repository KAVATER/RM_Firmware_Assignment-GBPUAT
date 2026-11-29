# Stretch Tasks

Optional stretch deliverables are organized here separately from the core 7-stage temperature/Modbus firmware.

## Contents

- **`S1_partial_discharge/`** — Partial-discharge channel processor (`pd_proc.h`, `pd_proc.c`, `pd_cli.c`), outputs (`pd_features.csv`, `pd_histogram.csv`), and [its own README](S1_partial_discharge/README.md)
- **`S5_modbus_fuzz/`** — Standalone Modbus RTU fuzzer (`fuzz_modbus.c`) compiled with AddressSanitizer and UndefinedBehaviorSanitizer, plus [its own README](S5_modbus_fuzz/README.md)

---

## S1: Partial-Discharge Channel (`data/pd_capture.csv`)

### How to Run
From the repository root:
```bash
make pd
```
Runs `./pd_analyzer` across the 100 power cycles (`25,600` samples @ `12,800` S/s, `256` samples per 50 Hz cycle) in `data/pd_capture.csv` and writes:
- `S1_partial_discharge/pd_features.csv` (`cycle,baseline,pulse_count,max_amp,mean_amp`)
- `S1_partial_discharge/pd_histogram.csv` (`bin,pulses` for 16 × `22.5°` bins)

Unit tests covering baseline selection (`sorted[127]`), `> baseline + 150` pulse runs, first-maximum tie-breaking, and integer-floor `mean_amp` run automatically inside `make test`.

### Pattern & Non-Discharge Analysis
Across the 100 cycles (`280` total detected pulses), the phase histogram shows two nearly symmetric PRPD clusters in the positive rising quadrant (`22.5°–90°`, bins 1–3 peaking in bin 2 with `69` pulses) and negative rising quadrant (`202.5°–270°`, bins 9–11 peaking in bin 10 with `74` pulses), characteristic of **internal void/cavity partial discharge** in solid insulation where ionization ignites on the rising voltage slope of both AC half-cycles. In contrast, the `21` pulses in **bin 6 (`135.0°`, cycle 19 and consecutively across cycles 60–79)** are **not discharge at all**: all 21 peak on the exact same sample index `96` (`0` phase jitter) with nearly constant amplitude (`400–526` counts), indicating **synchronous external switching / gate-trigger interference** rather than stochastic PD; similarly, the `8` isolated single-cycle impulses across bins 4, 5, 7, 8, 12, and 13 reflect non-repeating external EMI spikes.

---

## S5: Modbus RTU Fuzzing (ASan + UBSan)

### How to Run
From the repository root:
```bash
make fuzz
```
Compiles `S5_modbus_fuzz/fuzz_modbus.c` with `-fsanitize=address,undefined` and feeds **1,500,000 frames** (random noise `0–300` bytes, valid-CRC mutated frames, boundary `FC03`/`FC04`/`FC06`/`FC16` payloads, small `tx_cap` values, and 16-byte buffer guard canaries) into `modbus_process_frame()`.

### Findings
- **Run result:** `FUZZ PASS: 1500000 frames | ok=6524 | exceptions=666221 | silent/dropped=827255`
- **Issues found / fixed:** **0 AddressSanitizer errors, 0 UBSan errors, and 0 buffer-canary/CRC/length invariant violations** — explicit `rx_len` checks, `uint32_t` bounds math `(uint32_t)start + (uint32_t)qty`, and `tx_cap` guards prevented overflows and out-of-bounds reads/writes across all 1.5M frames.
