
# RM Firmware Project Instructions

## Project Context
This is a C99 embedded firmware project for a Rugged Monitoring temperature-monitoring unit.

Target hardware: STM32 NUCLEO-F401RE (Cortex-M4).
Host simulation: PC/WSL using a mock HAL and CSV replay.
Architecture: ISR -> sample ring -> application processing -> Modbus RTU.

Read README.md, relevant headers and source files before proposing changes.

## Mandatory Coding Constraints
- Use C99.
- Compile with -Wall -Wextra -Werror.
- No malloc or dynamic allocation after startup.
- No recursion.
- No float or double in src/ or inc/.
- No stdio.h or FILE in src/ or inc/.
- Keep PC-specific file I/O inside hal/hal_wsl_mock.c.
- Use fixed-width integer types from stdint.h.
- Keep memory usage within the 16 KB RAM budget.
- Avoid unnecessary global variables.
- Do not introduce external dependencies without approval.

## Architecture Rules
- Preserve the existing HAL abstraction.
- Application logic must not depend on PC-specific APIs.
- Keep ISR execution short and deterministic.
- The ISR should enqueue samples; processing belongs in the main application flow.
- Preserve the existing seven-stage signal-processing architecture.
- Keep hardware-specific code inside the HAL layer.

## Development Workflow
Before changing code:
1. Inspect the relevant source and header files.
2. Understand existing data structures and function contracts.
3. Identify affected modules and tests.
4. Explain the proposed change briefly.

After changing code:
1. Build using make clean && make all.
2. Run make test.
3. Check compiler warnings and errors.
4. Check that existing tests still pass.
5. Add tests for new functionality.
6. Run make stm32 when changes affect target firmware.

Never claim a build or test passed unless you actually ran it.

## Implementation Rules
- Prefer small, focused changes.
- Do not rewrite working modules unnecessarily.
- Preserve public interfaces unless a change is justified.
- Handle integer overflow, signed division and boundary conditions carefully.
- Document units, scaling factors and sentinel values.
- Do not silently change Modbus register mappings.

## Current Implementation Status
Completed:
- Timestamp validation and gap detection.
- ADC range checking and fault detection.
- Median-of-5 filter.
- Sample ring buffer.
- Existing Unity tests.
- Stage 4: PT100 / IEC 60751 integer conversion.
- Stage 5: IIR smoothing.

Remaining:
- Stage 6: Alarm state machine.
- Stage 7: Modbus RTU server.

## Important Engineering Principle
Correctness, deterministic behavior, testability and resource constraints take priority over code brevity.
