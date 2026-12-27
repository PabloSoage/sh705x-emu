# 🚀 sh705x-emu Beta v0.9.0 — the emulated ECU can be flashed, and a second chip

A flashing tool can now erase and program the emulated ECU, and the emulator keeps the
result as a file. The SH7058 joins the SH7059, contributed by @joshtgl.

> **Context:** checked with the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36), on Windows. Every test that needs a dump passes with one: 349.
>
> **Deliverables:**
> - `sh705x-v0.9.0-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 16, versionName
>   0.9.0. Signed with the same key as before, so they install over 0.8.1.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll`, with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. Flashing the emulated ECU

- `sh705x sm3 --flash original.bin --eeprom eeprom.bin --flash-out flashed.bin
  --eeprom-out written.bin` is a bench. A tool can stop the ECU in the boot loader of its
  own flash, load a program into the RAM and have it erase and program the flash.
- The result goes to the new files a second after the last write. Existing files are never
  overwritten, and a save the disk refuses is tried again.
- The software's checksums are checked on saving, and in `sh705x info`.
- The bench switches the ECU off and on when a tool asks for the boot loader, or through
  pin 15 of the J2534 library.
- **Tested end to end with this project's own flasher, not yet with PCMflash.** Writing the
  EEPROMs over CAN has not been tried either; what is tested is that they are kept.
- Erasing and programming take no time, and a request for the boot loader sent only once
  may be lost while the ECU starts.

## 2. The J2534 library

- `PassThruSetProgrammingVoltage` works, and 29-bit identifiers below 0x800 are told apart
  from 11-bit ones. **Update the library and the emulator together** to use either.
- A request that fits one frame no longer needs a flow-control filter, so functional OBD
  requests on 7DF go through. By @joshtgl
  ([#2](https://github.com/PabloSoage/sh705x-emu/pull/2)).
- The log also records channels, configuration, pins and unknown calls. It holds everything
  read and written, VIN included: look at it before sharing it.

## 3. The SH7058, experimental

By @joshtgl ([#3](https://github.com/PabloSoage/sh705x-emu/pull/3)).

- `--chip sh7058` in `info`, `disasm`, `trace` and the window: 1 MB of flash, its own memory
  map and a watchdog that resets the chip.
- It is the chip alone, with no board and no engine, tested with synthetic programs only.
  [What is modelled](https://github.com/PabloSoage/sh705x-emu/blob/main/docs/reference/sh7058.md),
  with the manual's pages.
- Flashing works on the SH7059 only.

## 4. Fixed

Reading the fault codes asks again when the ECU does not answer, and never shows a missing
answer as "no codes".

## 5. Upgrading

Install the APK over 0.8.1. The Windows programs need nothing but the zip. To update the
J2534 library, run `register.ps1` again with the new files.
