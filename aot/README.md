# `sh705x-aot` — Static Native AOT Recompiler (SH-2E / SH7059)

Standalone static ahead-of-time (AOT) recompiler in `aot/` that translates discovered SH-2E firmware in the 1.5 MB SH7059 flash ROM into C99, compiles it with `clang -O2 -march=native` into a native `.so`, and executes it through `sh7059::AotEngine` with 100% bit-exact parity against the interpreter.

## Architecture

- **`aot/src/discover.rs`**:
  - Runs a warmup pass (`--warmup-steps`, default `100_000_000`) with `Machine::enable_coverage()` to capture executed flash PCs and `VBR`.
  - Seeds recursive-descent disassembly from reset vectors, `0`/`VBR` interrupt vector tables, `BRA`/`BSR` (`0xAxxx`/`0xBxxx`) targets, `MOV.L @(disp, PC)` (`0xDxxx`) literal-pool code pointers, and uncovered warmup PCs.
  - Groups basic blocks (up to 32 insns, never splitting a delayed branch from its delay slot) into regions (up to 16 blocks per region).
- **`aot/src/emit_sh2e.rs`**:
  - Emits `common.h`, `dispatch.c` (`AOT_ENTRIES[]` populating flat `fn_table[786432]`), and 32 parallel C99 shards (`shard_00.c .. shard_31.c`).
  - Uses a single block-entry budget/timer check (`cpu->cycles + max_cyc >= host->next_event || cpu->instructions + max_insns > host->end_insns`), `musttail` region chaining, inline big-endian RAM/ROM loads & stores (`__builtin_bswap16`/`32`), exact `T`/`M`/`Q`/`S` flags, exact delay-slot `addr = target - 2` PC-relative addressing, and an inline `host->fpu_op` callback to `sh2e::Cpu::step_fpu_arith` for bit-exact round-to-zero FPU arithmetic without exiting blocks.
  - Falls back cleanly to `cpu.step(chip)` (`EXIT_INTERP`) on peripheral I/O (`0xFFFF_C000..`), misaligned accesses, `TRAPA`, `SLEEP`, or `Illegal`.
- **`aot/src/build_so.rs` & `aot/src/runtime.rs`**:
  - Parallel `clang -O2 -march=native -fPIC` compilation (~8s) and `AotRuntime` (`impl sh7059::AotEngine`).

## CLI Usage (WSL / Linux)

```bash
# Build the standalone AOT compiler & runner
RUSTFLAGS="-C target-cpu=native" cargo build --release --manifest-path aot/Cargo.toml

# 1. Compile 1.5 MB SH7059 flash into a native shared library (~8.4s)
./aot/target/release/sh705x-aot compile --flash /path/to/ecu.bin --out /tmp/sh7059_aot.so

# 2. Run trace / bench using the compiled .so
./aot/target/release/sh705x-aot trace --aot /tmp/sh7059_aot.so --flash /path/to/ecu.bin --max 200000000
./aot/target/release/sh705x-aot bench --aot /tmp/sh7059_aot.so --flash /path/to/ecu.bin --rpm 800

# 3. Lockstep bit-exactness verification against the interpreter
./aot/target/release/sh705x-aot verify --aot /tmp/sh7059_aot.so --flash /path/to/ecu.bin --rpm 800 --max 50000000
```

## Benchmarks (WSL, `taskset -c 0`, Ryzen 9 9950X3D)

| Benchmark | Baseline | Stage 1 (Interpreter) | Stage 2 (Static AOT) | Speedup vs Baseline | Host Instrs / Step |
|---|---:|---:|---:|---:|---:|
| **Bench 1** (`trace`, 200M) | 333.6 M/s | 365.4 M/s | **476.3 M/s (`0.420s`)** | **1.43x** | **25.5** (was 66.8) |
| **Bench 2** (`bench` idle, 5s ECU) | 308.3 M/s (`4.436x` RT) | 325.2 M/s (`4.679x` RT) | **570.2 M/s (`8.189x` RT)** | **1.85x** | **24.5** (was 75.1) |
| **Bench 3** (`bench --rpm 800`, 5s ECU) | 290.8 M/s (`4.194x` RT) | 307.8 M/s (`4.440x` RT) | **499.0 M/s (`7.184x` RT)** | **1.72x** | **25.6** (was 76.2) |

- **Bit-exactness:** `verify --rpm 800 --max 50000000` passed with `0` mismatches and identical 80 KB RAM (`50000000 instructions, 59126943 cycles`); `trace --max 200000000` matched exact `200000000 instructions, 231529852 cycles`, `PC 0x000069E6`, `SR 0x00000000`, `VBR 0x0017FC50`, `R15 0xFFFE93D0`, `exceptions 6425 (last vector Some(196))`.
