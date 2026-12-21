# 🚀 sh705x-emu Beta v0.6.0 — variables by A2L name, a flash map, calibrations compared object by object

An A2L is now read for its values, not only its names. The window watches and plots RAM
variables by name and draws the whole flash with what the A2L covers. The command line
shows variables while the ECU boots and compares two images object by object. The
interrupts come with their priority and their rate, and any input pin can take a train of
pulses.

> **Context:** checked against the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36) and its full A2L, on Windows. Every test that needs a dump passes with one:
> 308 in all, 10 more than in 0.5.0.
>
> **Deliverables:**
> - `sh705x-v0.6.0-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`, each carrying its own C runtime.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 11, versionName
>   0.6.0. Signed with the same key as before, so they install over 0.5.0.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll` with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. The A2L, read for values

- `MEASUREMENT`s are read with their data type, byte order and conversion. The conversions
  covered are `IDENTICAL`, `LINEAR`, `RAT_FUNC` and `TAB_INTP`/`TAB_NOINTP`.
- `CHARACTERISTIC`s (values, curves, maps, blocks) are read with their record layouts and
  axes:
  - `STD_AXIS` points stored in the object's own record;
  - `COM_AXIS` through `AXIS_PTS`;
  - `FIX_AXIS`;
  - `COLUMN_DIR` and `ROW_DIR` storage.

## 2. The window (`sh705x-gui`)

- **Variables tab:** finds the A2L's variables by name or description and watches them,
  converted, live. A variable with no name can be watched by address and type.
- **Plot tab:** draws the watched variables over the last 1 to 40 s of ECU time, each on
  its own scale.
- **Interrupts tab:** lists each vector with the priority level it was taken at, its source
  (CMI10B, ICI0A, OSI8A…), the count since power-on and the rate over the last second of
  ECU time.
- **Flash map window:** shows the whole flash, a pixel for every 16 bytes:
  - code run since the window opened;
  - maps found by their descriptors, green where the A2L describes them and yellow where
    it does not;
  - the A2L's other calibration data;
  - other data;
  - erased flash.

  Hovering names the address and the A2L object there; a click shows the code there.

## 3. The command line (`sh705x`)

- **`boot --a2l <file> --show <name>… [--sample <instructions>]`:** boots the ECU and
  prints the variables by name every that many instructions, and at the end.
- **`caldiff --a2l <file> <a.bin> <b.bin> [--show <object>] [--a2l-b <other>]`:** lists
  which objects differ, in how many cells and by how much. `--show` prints them in full
  with their axes. On the Astra's original flash against the DPF/EGR file of December
  2024, it finds 43 of 4677 objects changed.
- **`a2l --a2l <file> --show <text>`:** searches the measurements and objects by name or
  description.
- **`flashmap --flash … --a2l … --out map.png`:** writes the flash map as a PNG and counts
  each kind. On the Astra after 100 M instructions at 800 rpm:
  - 14.4 % of the flash is code that ran;
  - the full A2L describes the cells of 925 of the 946 maps found.
- **`--pulse-train <pin>@<µs high>:<µs low>,…`:** repeats those pulses on TI0A-D, TI10 or
  TIO3A-TIO5D, in every command that boots the ECU. On TIO3A, the alternator's F-terminal,
  2000:8000 reads 20.0 % and 7000:3000 reads 70.0 %, the same as `--tio3a`.

## 4. The MCP server (`sh705x-mcp`)

- `open` takes an `a2l`, and a new `variables` tool reads RAM by its names, converted.
- `interrupts` gives each vector's level, source and rate over the last second of ECU time.
