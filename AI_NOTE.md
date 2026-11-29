# AI Usage Note

This repository was developed by **Kush** with AI coding-assistant support (Antigravity) used for scaffolding, test expansion, code review, and documentation.

## Division of Work

- **Author-implemented & directed:**
  - Core architecture planning, Git/SSH repository workflow, and verification checks across every stage.
  - **Stage 4 (PT100 / IEC 60751 Integer LUT)**: Implemented `inc/pt100.h` and `src/pt100.c` (44-entry integer resistance LUT in 0.0001 Ω units with `int64_t` linear interpolation) and verified ≤ 0.006 °C error.
  - **Stage 5 (IIR Smoother)**: Implemented the `y = y + (x - y) / 8` fixed-point smoother, initialization logic, and initial PT100/IIR Unity tests in `src/app_rm_core.c` and `test/test_rm_core.c`.
  - Audited compiler constraints, HAL isolation, and simulation CSV outputs at each stage.

- **AI-assisted:**
  - HAL CSV replay mock (`hal/hal_wsl_mock.c`) and STM32 HAL GPIO/UART/ADC scaffolding (`hal/hal_stm32.c`).
  - Stages 1–3, 6, and 7 modules (`sample_ring`, `fault_det` including 3-sample `OPEN`/`SHORT` and 300-sample `STUCK`, `median_filter`, `alarm_sm`, `modbus_ctx` including Page 3 register map/bounds alignment, and `app_get_60s_minmax()` 60 s history) plus Unity unit test suites (`test/test_rm_core.c`).
  - Stretch deliverables in `stretch/` (`S1` partial-discharge processor and `S5` 1.5M-frame ASan+UBSan Modbus fuzzer).
  - Documentation (`README.md`, `design_note.tex`, `stretch/README.md`, per-task stretch `README.md` files, and this note); `design_note.pdf` was compiled from `design_note.tex` by the author.

## Independent Verification Performed

Every AI-assisted change was reviewed against the specification and independently verified via:
1. Strict C99 compilation (`-std=c99 -Wall -Wextra -Werror`) with both host `gcc` and `arm-none-eabi-gcc` (Cortex-M4 STM32 build and `-mcpu=cortex-m0plus` check).
2. Automated Unity unit test execution (`make test` — 35 tests, 0 failures).
3. AddressSanitizer + UndefinedBehaviorSanitizer fuzzing (`make fuzz` — 1,500,000 Modbus frames, 0 errors).
4. Full-dataset replay inspection (`./rm_firmware` generating `events.csv` and `modbus_responses.csv`, and `make pd` generating `stretch/S1_partial_discharge/pd_features.csv` and `pd_histogram.csv`).

## Where AI Decisions Were Overruled

- **Sensor Fault Rules & Modbus `IR8` Mapping:** AI initially implemented immediate 1-sample `FAULT_OPEN` / `FAULT_SHORT` confirmation without `FAULT_STUCK`, and mapped Modbus input register `IR8` to `ring.drop_count`. Checking the implementation against the specification caught both mismatches, overriding AI's choices so `fault_det` enforces 3-sample `OPEN`/`SHORT` and 300-sample `STUCK`, and `IR8` counts bad-CRC frames (`crc_err_count`).

