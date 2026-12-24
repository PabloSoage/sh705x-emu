# 🚀 sh705x-emu Beta v0.8.0 — pilots, a turbocharger with a shaft, calibration over MCP

The engine model now burns each injection on its own and can turn the turbocharger's shaft.
Agents can read and change a map by its A2L name. Most of this follows a comparison with the
sister project, tc179x-emu.

> **Context:** checked with the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36), on Windows. Every test that needs a dump passes with one: 321.
>
> **Deliverables:**
> - `sh705x-v0.8.0-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 14, versionName
>   0.8.0. Signed with the same key as before, so they install over 0.7.1.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll`, with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. The cylinder

- **Pilot injections.** Up to three, each with its own ignition delay and burn. Where they
  come is read from the injectors' pulses. Their fuel comes from the firmware's own map of
  injection time by rail pressure, read from the flash you load; its place is known on AX36,
  AX39, AZ03 and AZ07.
- On AX36 with the injectors firing: two pilots of 1.0 and 1.2 mm³ at 800 rpm, one of
  3.3 mm³ at 1500 rpm and one of 0.4 mm³ at 2500 rpm and full pedal.
- Firmware whose immobiliser is shut fires no injector. The model then burns a single
  injection, as before.
- **The ignition delay** now adds up along the compression (Livengood and Wu). It used to be
  frozen at the gas the fuel met, which lit early pilots too late.
- **The pressure curve** of the last cycle is drawn in the window.

## 2. The turbocharger

- Its speed is shown.
- **`shaft=1`** takes the boost from a shaft with its own inertia, driven by the exhaust
  through the vanes. By default the boost still follows the car's readings.
- Held at the car's fuel and usual vanes, it settles within −11…+13 % of the car's boost at
  six points from 1500 to 4000 rpm. The vanes' area is fitted through the model's own power
  balance, so this is a check of consistency and not a measurement of the turbocharger.

## 3. Also in the model

- The piston crown's temperature.
- The highest value of each figure since power-on, with a button to clear them.
- `--engine-physics name=value,...` changes the model's constants in `sh705x plant` and
  `injection-scenarios`.
- `injection-scenarios accel --at <s>:<key>=<value>` changes a sensor or a constant on the
  way.

**None of it is measured.** Shaft inertia, wheel size and the piston's figures are assumed.

## 4. MCP

- `calibration` reads an object by its A2L name.
- `set_calibration` changes one cell of it in the emulated flash. No file is written.
- `faults` lists the fault codes' tests as the firmware runs them.
- `set_engine_physics` sets the model's constants.

## 5. Android

The engine card has the turbocharger's shaft as a check box, and its text has the new
figures. The pressure curve is in the window only.

## 6. Upgrading

Install the APK over 0.7.1. The Windows programs need nothing but the zip.
