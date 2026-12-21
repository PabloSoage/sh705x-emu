# 🚀 sh705x-emu Beta v0.5.0 — the firmware compiled to native code, an MCP server for agents, and the whole debugger on Android

Two months of work since 0.4.3: the injector outputs fire, the watchdog timer and the
alternator's field signal are modelled, the interpreter is about 30 % faster and the
firmware can run as native code (about 1.7× faster again, with the same results). Agents
get an MCP server; the Android app gets the window's debugger and its map editor.

> **Context:** checked against the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36), on Windows and on the Android emulator; every test that needs a dump
> (298 in all) passes with one.
>
> **Deliverables:**
> - `sh705x-v0.5.0-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and, new,
>   `sh705x-mcp.exe`. They carry their own C runtime.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 10, versionName
>   0.5.0. Signed with the same key as 0.3.x and 0.4.x, so they install over them.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll` with `register.ps1`. The 32-bit DLL
>   now carries its C runtime too: no Visual C++ redistributable needed.
>
> **No firmware comes with any of them.**

---

## 1. The firmware as native code (`--aot`)

- `sh705x aot-compile --flash … --rpm 800 --out fw.dll` runs the firmware once, then
  translates the SH-2E code it saw to C and builds it with clang into a library for this
  flash. `--aot fw.dll` then runs it natively between chip events; whatever it did not see
  stays on the interpreter.
- **Same results:** `sh705x aot-verify` runs both side by side and compares the whole state
  every few hundred instructions (200 M instructions equal on the Astra). **About 1.7×
  faster** at 800 rpm.
- In the window: `--aot`, or "Native code (optional)" on the load screen. The status bar
  says whether it is in use. Breakpoints, the maps window and plugin probes need to see
  every instruction, so they turn it off while they are on.
- On Android: `aot-compile --target android-arm64` (or `android-x86_64`) builds it with the
  NDK, and the app's load screen takes it.

## 2. An MCP server for agents (`sh705x-mcp`)

- The emulated ECU over the Model Context Protocol on stdio:
  `claude mcp add sh705x -- sh705x-mcp`.
- 21 tools:
  - `open` a flash (with its EEPROM, a native library, the other nodes on the bus and
    periodic frames), then `run` it in ECU time or `step` it;
  - `breakpoints`, `watch` and `watch_hits`, `registers`, `disassemble`, `read_memory`,
    `write_memory`;
  - `set_engine`, `sensors`, `set_plants`;
  - `elm` (ELM327 command lines), `read_dtcs`, `can_log`, `interrupts`;
  - `trace_maps` and `maps`.
- Nothing runs between calls, so the same calls give the same answers.

## 3. Android: the window's debugger and map editor

- **"Debug" tab:**
  - the code around the PC or an address, with a breakpoint set by a tap;
  - stepping one, a hundred or ten thousand instructions;
  - the registers, a memory window, the CAN frames, the interrupts and an ELM327 console.
- **Maps:**
  - change a cell from the heat map or the table; it is written to the flash image and to
    the RAM copy the firmware reads;
  - "Revert this map", and "Save flash as…" to the phone;
  - "Compare with…" another flash: Δ per map, and the filter DIFF.
- **Engine tab:**
  - flat out;
  - a recorded drive (the window's `--drive` CSV);
  - every A/D input as a raw code.

## 4. The chip and the board

- **Injector outputs:** the ATU-II's corrected angle clock, channel 1 compares and DCNT8
  rewrites are modelled, so the injector outputs fire when the firmware may inject. This
  public build keeps them off, as the window and README say.
- **Watchdog timer** (interval and watchdog modes, ITI) and SYSCR1/SYSCR2: the firmware runs
  the WDT as an interval timer and waits on its overflows. Because of that the boot takes
  longer, so `obd` now boots 80 M instructions by default instead of 40 M.
- **TIO3A** is an input capture: the alternator's F-terminal signal (identifier 0x114D).
- **PJ10** carries the monitoring heartbeat, which clears P060A.
- **The car's load for free engine speed:**
  - the MZ4 gearbox's ratios and the final drive;
  - the turbo's boost in overrun;
  - the volumetric efficiency with boost;
  - the EGR valve reading below 0 %, as the firmware expects.
- **Two more analog inputs identified**, by the fault codes their range checks report:
  - AN5 is a third exhaust gas temperature (P242C/D);
  - AN16 is a second wideband oxygen voltage (P0131/2).

## 5. Tools

- **About 30 % faster interpreter:**
  - one-load instruction fetch;
  - straight runs between chip events;
  - RAM checked before flash on reads.
- **`obd`** takes `@wait`, `@peek`, `@adc` and `@cover`; there is code coverage per flash
  halfword, and RAM bytes can be held at a value.
- **Names:**
  - an ASAP2 (A2L) file names RAM variables and maps;
  - it can be checked against the ECU's answers to an opendash profile.
- **The window** chooses on the command line what runs and shows at the start, and puts a
  recorded drive on the inputs (`--drive`).
- **CI** says which tests it could not run (those that need a dump). A synthetic SH-2E
  firmware, assembled by the tests, runs the whole chip on CI.
- **`injection-scenarios/`** (build it yourself, not in these binaries):
  - scenario, grid and dyno off idle;
  - a recorded pedal with the engine free in gear;
  - `--eeprom`, `--can` and `--aot`.

---

## 6. Upgrading

- **Windows:** unzip over the old folder. `sh705x-mcp.exe` is new.
- **Android:** install over 0.4.3; same key, same data. The in-app updater offers it.
- **J2534:** replace the DLLs and run `register.ps1` again as administrator.

---

*Checked against an Opel Astra J 1.7 CDTI (A17DTJ) in the emulator. Windows programs built
by the release workflow from the tagged commit, checked to import no Visual C++ runtime.
Release APKs built from the tagged commit and signed with the same key as 0.3.x and 0.4.x
(certificate SHA-256 `5ff00c0a…f515c2`).*
