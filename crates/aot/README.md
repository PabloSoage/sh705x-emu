# `aot`: the firmware compiled to native code

The interpreter runs the SH-2E one instruction at a time. This crate compiles the
firmware's code ahead of time into C, builds it with clang into a shared library for the
machine it runs on, and lets `Machine::run` execute it natively between chip events. The
results are the interpreter's, instruction for instruction and cycle for cycle.

## Use

```sh
# Build the library once per flash image (and per machine: it is built -march=native).
sh705x aot-compile --flash ecu.bin --rpm 800 --out ecu.dll      # .so on Linux

# Then add --aot to any command that boots the ECU.
sh705x bench --flash ecu.bin --rpm 800 --aot ecu.dll
sh705x obd   --flash ecu.bin --aot ecu.dll 0100

# Check it against the interpreter: both run side by side from reset, registers and RAM
# compared every --chunk instructions.
sh705x aot-verify --flash ecu.bin --rpm 800 --aot ecu.dll --max 200000000
```

`injection-scenarios` and `sh705x-gui` take `--aot` too; the GUI also on its load screen,
and its status bar says whether the native code is in use (breakpoints, the maps view and
plugin probes need every instruction, so they turn it off while they are on). clang is
looked for in `SH705X_CLANG`, then on the PATH, then (Windows) in
`C:\Program Files\LLVM\bin`. A library records the flash it was compiled from and only
loads with that flash, and with this version of the interface.

### On Android

The phone has no compiler, so its library is built on a computer with the Android NDK
(`ANDROID_NDK_HOME`, else the newest NDK in the SDK):

```sh
sh705x aot-compile --flash ecu.bin --rpm 800 --target android-arm64 --out ecu-arm64.so
# android-x86_64 for the emulator or a Chromebook
```

Copy it to the phone and choose it on the app's load screen ("Native code (optional)…").
The app copies it into its own storage, read-only, and loads it from there; the status
line then says "Native code", or "Native code: off" while the maps view, a breakpoint or a
plugin's probes need every instruction.

## How it works

- **Finding the code** (`discover.rs`): the warm-up runs the ECU (as the command's
  options describe it) for `--warmup` instructions with coverage on, which records every
  instruction executed and every address reached other than by falling through (branch
  and computed-jump targets, handlers, returns from interrupts). Code is then found from
  the vectors at 0 and at VBR, every `BRA`/`BSR` target and code pointer in a literal pool
  in the flash, and what the warm-up saw. Every address the warm-up jumped to starts a
  block, so a `JMP @Rn` into the middle of a table lands on native code.
- **The C** (`emit_sh2e.rs`): blocks of up to 32 instructions, grouped into regions that
  chain with tail calls. Each block checks once, on entry, that it ends before the next
  chip event and the instruction limit. RAM and flash are read and written in place; the
  FPU's arithmetic is the core's own (`step_fpu_arith`), called from the C.
- **The peripherals**: a register access from native code calls back into the chip
  (`mem_read`, `mem_write`) with the cycle the interpreter would make it at, so the timers,
  CAN, A/D, serial ports and DMA see the same accesses at the same times. If the access
  leaves an interrupt request pending or brings the next event closer, the native code
  stops after that instruction and the interpreter goes on, as its own loop would.
- **Held RAM** (`ram_hold`, which tools use to pin a variable): a store into a 64-byte line
  with a held byte goes through the chip, which keeps the held value.
- **Left to the interpreter**: code in RAM, `TRAPA`, `SLEEP`, `MAC`, `TAS` and the like,
  an exception, and a register access in a delay slot. When native code has no entry for
  an address, the interpreter runs until it reaches one.

`AOT_STATS=1` prints why the native code returned. `AOT_WINDOW=from:to` runs natively only
for instruction counts in that range, for finding by halving where a scenario first parts
from the interpreter.

## Speed

On a Ryzen 9 9950X3D (Windows, clang 21), `bench --rpm 800`: 5 s of ECU time in 0.62 s
against 1.07 s with the interpreter (real-time factor 7.8 against 4.7), the same
346 668 490 instructions. Building the library takes about 9 s.

## Tests

`tests/synthetic.rs` compiles the synthetic firmware of `sh7059/tests` (it touches every
peripheral), runs it side by side with the interpreter, with and without held RAM, and
checks that a library refuses another flash. Without clang it says it skipped.

This is the one crate of the workspace with `unsafe` (loading the library and calling it).
The generated C and the library derive from a flash image and are never committed.
