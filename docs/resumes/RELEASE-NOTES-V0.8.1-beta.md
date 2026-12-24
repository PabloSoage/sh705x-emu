# 🚀 sh705x-emu Beta v0.8.1 — the particulate filter's pressure, the curve on Android

A sensor that was stuck at zero now follows the air, and the Android app draws the cylinder
pressure.

> **Context:** checked with the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36), on Windows. Every test that needs a dump passes with one: 322.
>
> **Deliverables:**
> - `sh705x-v0.8.1-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 15, versionName
>   0.8.1. Signed with the same key as before, so they install over 0.8.0.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll`, with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. The particulate filter's differential pressure

- The plants now drive AN11 by the air through the engine: 1 kPa at idle, 20 kPa at
  110 g/s. The table is the car's medians over some 760,000 readings.
- It used to stay at 0 kPa. Where the injectors fire at full load, the firmware took the
  filter for missing (P244A) and cut the fuel within ten seconds, to 10 mm³ from 51 at
  3800 rpm. It now holds full load.
- A value set by hand on that sensor stays.

## 2. Android

The engine card draws the last cycle's cylinder pressure, with its peak and TDC marked, as
the window does.

## 3. The exhaust temperature protection

A question the last notes left open. With the car's EEPROM and its own frames, the original
calibration does not reach it: 60 s of full pedal at 3000 to 4200 rpm, in air at 20 and
40 °C, settle at 548 °C at most on the first sensor, and the limit starts at 640 °C. The
temperature is the model's, which is within −66…+50 K of the car at full load.

## 4. Upgrading

Install the APK over 0.8.0. The Windows programs need nothing but the zip.
