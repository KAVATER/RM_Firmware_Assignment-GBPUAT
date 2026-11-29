# Rugged Monitoring — PT100 RTD & Modbus RTU Embedded Firmware

C99 embedded firmware for a PT100 RTD temperature monitor with a Modbus RTU slave server, targeting **STM32 NUCLEO-F401RE** (with Cortex-M0+ / ≤16 KB RAM constraints) and running identically on **Linux**, **macOS**, and **Windows (WSL)** via a CSV-replay mock HAL.

---

## Architecture (7-Stage Signal Path)

```text
1 Hz ISR / Mock Tick ──▶ sample_ring (64-slot lock-free ring buffer)
                              │
                              ▼
  Stage 1: Timestamp Check      (reject t <= last_t, log DATA_GAP on jumps)
  Stage 2: Range Gate & Faults  (6 <= counts <= 4089; 3x OPEN/SHORT, 300x STUCK; 10 good to clear)
  Stage 3: Median-of-5 Filter   (rejects 1–2 sample electrical noise spikes)
  Stage 4: PT100 LUT Conversion (IEC 60751 integer LUT, 0.01 °C resolution)
  Stage 5: IIR Smoother         (y = y + (x - y) / 8; IR0 rounded to 0.1 °C)
  Stage 6: Alarm State Machine  (NORMAL / WARNING / ALARM / SENSOR_FAULT with hysteresis & debounce)
  Stage 7: Modbus RTU Server    (Slave 0x11, CRC-16, FC03 / FC04 / FC06 / FC16, exceptions 01/02/03)
```

### Engineering Constraints
- **Strict C99** (`-std=c99 -Wall -Wextra -Werror`)
- **Zero dynamic allocation** (`malloc`/`free` never used) and **zero recursion**
- **Zero floating-point** (`float`/`double`) and **zero `stdio.h`/`FILE`** in `inc/` and `src/`
- **HAL isolation**: all PC CSV/file I/O lives in `hal/hal_wsl_mock.c`; target MCU drivers live in `hal/hal_stm32.c`

---

## Quick Start (Linux, macOS, Windows WSL)

### Prerequisites
- **Linux / Windows (WSL - Ubuntu/Debian)**: `sudo apt install build-essential` (or `clang` and `make`)
- **macOS**: `xcode-select --install` (provides `clang` and `make`; optionally `brew install gcc cmake`)
- **STM32 cross-build (optional)**: `arm-none-eabi-gcc` and STM32CubeF4 under `third_party/STM32CubeF4/`

---

### 1. Build (One Command)

**With `gcc` (default):**
```bash
make
```

**With `clang` (Linux / macOS / WSL):**
```bash
make HOST_CC=clang
```

This builds:
- `./rm_firmware` — the host simulation binary
- `./run_tests` — the Unity unit test runner
- `./pd_analyzer` — the partial-discharge (`S1`) CSV processor

*(Alternative using CMake with either compiler: `cmake -B build && cmake --build build` or `CC=clang cmake -B build && cmake --build build`.)*

---

### 2. Run the Unit Tests (One Command)

```bash
make test
```
*(Or with `clang`: `make HOST_CC=clang test`)*

Runs all **35 Unity tests** covering the ring buffer (empty, full, wrap-around), timestamp validation, sensor fault detection/recovery (`OPEN`/`SHORT` 3-sample confirm, `STUCK` 300-sample confirm + changed-value clear), median-of-5 spike rejection, PT100 conversion at known points, IIR smoothing, every alarm state transition (exact sample verification), CRC-16 test vectors, every Modbus exception path (`0x01`, `0x02`, `0x03`), and partial-discharge cycle/histogram processing (`S1`).

---

### 3. Run the Simulation on Starter Data

```bash
./rm_firmware
```

By default, `./rm_firmware` replays `data/temp_adc.csv` and `data/modbus_requests.csv` and generates:
- `events.csv` — timestamped `STATE`, `DATA_GAP`, `SAMPLE_REJECTED`, `FAULT_OPEN`, `FAULT_SHORT`, and `FAULT_CLEAR` events
- `modbus_responses.csv` — timestamped Modbus RTU hex response frames (and `-` for silent drops / broadcasts)

You can also pass custom CSV paths:
```bash
./rm_firmware path/to/adc.csv path/to/modbus_requests.csv
```

> **Note:** Running `make test` cleans up temporary test fixtures by removing `events.csv` and `modbus_responses.csv`. Run `make test` **before** `./rm_firmware` if you want the full-dataset CSV outputs preserved in the root directory.

---

### 4. Run the Partial-Discharge Channel (`S1`)

```bash
make pd
```

Processes [data/pd_capture.csv](data/pd_capture.csv) (100 cycles × 256 samples at 12,800 S/s) and generates [stretch/S1_partial_discharge/pd_features.csv](stretch/S1_partial_discharge/pd_features.csv) and [stretch/S1_partial_discharge/pd_histogram.csv](stretch/S1_partial_discharge/pd_histogram.csv). See [stretch/README.md](stretch/README.md) for the full S1 analysis.

**Pattern & Interference Summary:** Across the 100 power cycles, the phase histogram shows two nearly symmetric phase-resolved partial discharge (PRPD) clusters concentrated in the positive rising quadrant (`22.5°–90°`, bins 1–3 peaking in bin 2 with 69 pulses) and the negative rising quadrant (`202.5°–270°`, bins 9–11 peaking in bin 10 with 74 pulses), which is characteristic of internal void/cavity discharge in solid insulation where ionization occurs on the rising voltage slope of both half-cycles. In contrast, the 21 pulses in bin 6 (`135.0°`, occurring in cycle 19 and consecutively across cycles 60–79) are **not discharge at all**: every one lands on exact sample index `96` (`0` phase jitter) with nearly uniform amplitude (`400–526` counts), indicating synchronous external switching / gate-trigger interference rather than stochastic PD; similarly, the 8 isolated single-cycle impulses scattered across bins 4, 5, 7, 8, 12, and 13 reflect non-repeating external EMI spikes.

---

### 5. Run the Modbus Fuzzer (ASan + UBSan, 1.5M Frames)

```bash
make fuzz
```
*(Or with `clang`: `make HOST_CC=clang fuzz`)*

Compiles `stretch/S5_modbus_fuzz/fuzz_modbus.c` with `-fsanitize=address,undefined` and runs **1,500,000** frames (random noise, valid-CRC mutated frames, boundary `FC03`/`FC04`/`FC06`/`FC16` requests, and guard canaries) against `modbus_process_frame()`.

---

### 6. Cross-Compile for STM32 NUCLEO-F401RE (Optional)

```bash
make stm32
```

Produces `build/rm_firmware.elf`, `build/rm_firmware.bin`, `build/rm_firmware.hex`, and `build/rm_firmware.map`.

---

## Modbus Register Map (Slave ID `0x11` / Broadcast `0x00`)

### Input Registers (`FC04`, Read-Only)
| Register | Description | Format / Units |
| :--- | :--- | :--- |
| `IR0` | Smoothed temperature | `int16_t` in `0.1 °C` (`0x8000` if unprimed/faulted) |
| `IR1` | 60 s minimum temperature | `int16_t` in `0.1 °C`, `t_s > now - 60` (`0x8000` if none) |
| `IR2` | 60 s maximum temperature | `int16_t` in `0.1 °C`, `t_s > now - 60` (`0x8000` if none) |
| `IR3` | Alarm state | `0=NORMAL`, `1=WARNING`, `2=ALARM`, `3=SENSOR_FAULT` |
| `IR4` | Fault flags bitmask | `bit 0=OPEN (1)`, `bit 1=SHORT (2)`, `bit 2=STUCK (4)` |
| `IR5` | Events logged so far | `uint16_t` (saturates at `65535`) |
| `IR6` | Uptime high word | `last_t_s` (`uint32_t >> 16`) |
| `IR7` | Uptime low word | `last_t_s` (`uint32_t & 0xFFFF`) |
| `IR8` | Bad CRC frame count | `uint16_t` (saturates at `65535`) |

### Holding Registers (`FC03` / `FC06` / `FC16`, Read/Write)
| Register | Description | Default | Units |
| :--- | :--- | :--- | :--- |
| `HR0` | Warning threshold (`W`) | `850` (`85.0 °C`) | `0.1 °C` (`0 <= W < A`, `0..1500`) |
| `HR1` | Alarm threshold (`A`) | `950` (`95.0 °C`) | `0.1 °C` (`W < A <= 1500`) |
| `HR2` | Hysteresis (`H`) | `30` (`3.0 °C`) | `0.1 °C` (`5..100`) |
| `HR3` | Debounce sample count (`N`) | `10` | samples (`1..120`) |

---

## Repository Structure

```text
├── main.c                  # Platform-independent super-loop & 1 Hz ISR hook
├── Makefile                # Host (gcc/clang), unit test, ASan/UBSan fuzz, STM32 targets
├── CMakeLists.txt          # CMake host build & CTest configuration
├── AI_NOTE.md               # AI usage disclosure and independent verification summary
├── design_note.pdf         # Compiled <=4-page architecture & timing design note
├── design_note.tex         # LaTeX source for architecture, concurrency, memory & CPU design note
├── inc/                    # Core application & HAL interfaces
├── src/                    # Core C99 firmware modules (zero float / malloc / stdio)
├── hal/                    # hal_wsl_mock.c (CSV replay) & hal_stm32.c (STM32CubeF4)
├── test/                   # Unity unit tests (test_rm_core.c)
├── stretch/                # Stretch tasks (S1 partial discharge & S5 ASan/UBSan fuzzer), each with its own README
├── data/                   # Starter input datasets (temp_adc.csv, modbus_requests.csv, etc.)
├── test_run.log            # Captured log of full unit-test, S1 PD, and S5 fuzz verification runs
├── events.csv              # Generated event log from ./rm_firmware replay
└── modbus_responses.csv    # Generated Modbus response log from ./rm_firmware replay
```
