# 🚀 sh705x-emu Beta v0.7.1 — injection timing on AZ03 and AZ07, the physics checked

This release closes what 0.7.0 left open:

- the engine's physics now reads the firmware's own injection timing on every release it
  knows, not only on AX36 and AX39;
- the fuel limit by exhaust temperature is shown to act on the temperatures the physics
  feeds;
- the window's panel and the Android card have been seen running.

> **Context:** checked against the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36) and against the AZ03 and AZ07 images, on Windows and in the Android
> emulator. Every test that needs a dump passes with one: 314.
>
> **Deliverables:**
> - `sh705x-v0.7.1-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 13, versionName
>   0.7.1. Signed with the same key as before, so they install over 0.7.0.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll`, with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. Injection timing on AZ03 and AZ07

- On AX36 the function that stores the main injection timing is at 0x6B818.
- AZ03 and AZ07 have the same function, instruction for instruction, at 0x6CCE8 and
  0x6BF3C. Only the addresses in its literal pools differ.
- It stores the timing at `FFFF3B24` on AZ03 and `FFFF3B20` on AZ07 [DER]. On AX39 it is at
  `FFFF3974`, the same as AX36.
- At full pedal in 4th at 2700 rpm, AZ03 asks for 6.3° BTDC and AZ07 for 4.1° [MED].
- The model used to assume 4° on these releases; it now reads their own value.

## 2. The pulse against the timing asked for

- The electrical pulse of injector 1 was measured against `FFFF3974` from 1000 to 4000 rpm.
- Its start, in crank degrees, plus the timing asked for falls from 78° to 66° over that
  range.
- A fixed injector delay of some 0.6 ms, advanced by the firmware, would do that [DER].
- The model takes the timing asked for as the start of injection.

## 3. The fuel limit by exhaust temperature, on the temperatures fed

The test, on a copy of the flash with the exhaust protection's axis lowered by 200 °C:

- 40 s held at 3800 rpm, full pedal, 40 °C outside;
- **with the model's temperatures fed:** the firmware's factor falls to 0.69, its fuel
  limit from 51.0 to 35.2 mm³, and the exhaust settles at 462 °C;
- **without them:** nothing moves [MED].

On the original calibration the threshold (640 °C) is not reached in this build when full
load is held, because without the car's own frames the firmware halves the pedal. With
your car's frame:

```sh
injection-scenarios accel --flash flash.bin --eeprom eeprom.bin --can 4E9:<your bytes>@760 \
  --gear 5 --rpm 3800 --pedal-csv wot.csv --follow hold3800.csv --physics --feed-sensors \
  --ambient 40 --watch FFFF0E70 --watch FFFF0E44
```

## 4. Seen running

- **Android emulator (x86-64, API 37):** the card shows at idle on the firmware's torque,
  with the firmware's own timing (1.5° BTDC), 46.6 bar of peak pressure, oil at 2.05 bar
  and EGT1 at 209 °C. The feed check box stays set.
- **Window:** the panel in the screenshots of 0.7.0.

## 5. Upgrading

Install the APK over 0.7.0. The Windows programs need nothing but the zip.
