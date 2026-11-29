# Stretch S5: Modbus RTU Fuzzer (ASan + UBSan)

Standalone adversarial fuzz harness exercising `modbus_process_frame()` across `1,500,000` mutated frames with AddressSanitizer and UndefinedBehaviorSanitizer enabled.

## Files

- `fuzz_modbus.c` — Deterministic `xorshift32` fuzzer generating random noise frames (`0–300` bytes), arbitrary valid-CRC payloads, boundary `FC03`/`FC04`/`FC06`/`FC16` requests, tight `tx_cap` values (`0–12` bytes), and 16-byte buffer guard canaries

## Build & Run

From the repository root:

```bash
make fuzz
```

With Clang:

```bash
make HOST_CC=clang fuzz
```

## Results & What Was Verified / Hardened

- **Latest run:** `FUZZ PASS: 1500000 frames | ok=6524 | exceptions=666221 | silent/dropped=827255`
- **AddressSanitizer / UBSan faults:** `0` memory errors, `0` undefined-behavior errors, `0` guard-canary corruptions, and `0` response CRC/length invariant violations across all `1,500,000` frames
- **Guards exercised:** explicit minimum-length checks (`rx_len < 4`), widened `uint32_t` bounds math `(uint32_t)start + (uint32_t)qty` to prevent `uint16_t` overflow, exact `FC16` length/byte-count validation (`rx_len == 9 + byte_count`), and `tx_cap` buffer-bounds enforcement before encoding replies
