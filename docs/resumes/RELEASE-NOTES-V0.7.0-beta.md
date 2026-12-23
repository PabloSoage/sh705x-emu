# 🚀 sh705x-emu Beta v0.7.0 — the engine's physics beside the plants

The firmware works out the fuel, the injection timing and the boost. Until now nothing
said what that does to the engine. A model of the cylinder, the turbocharger, the coolant
and the oil now runs beside the plants, wherever they run:

- the window, the Android app, `sh705x plant` and the MCP server;
- `injection-scenarios`, which you build yourself.

The model gives peak cylinder pressure, combustion phasing, the exhaust temperatures and
back pressure, efficiency and g/kWh, and oil pressure and temperature. It can also feed
the firmware the coolant and exhaust temperatures it computes. **None of it is measured.**

> **Context:** checked against the Astra J's own flash and EEPROM (A17DTJ, Denso, SH7059,
> NCLSW420AX36) and its recorded drives, on Windows. Every test that needs a dump passes
> with one: 314 in all, 6 more than in 0.6.0.
>
> **Deliverables:**
> - `sh705x-v0.7.0-beta-windows-x86_64.zip`: `sh705x-gui.exe`, `sh705x.exe` and
>   `sh705x-mcp.exe`, each carrying its own C runtime.
> - `app-arm64-v8a-release.apk` and `app-x86_64-release.apk`: versionCode 12, versionName
>   0.7.0. Signed with the same key as before, so they install over 0.6.0.
> - `sh705x_j2534_x86.dll` and `sh705x_j2534_x64.dll`, with `register.ps1`.
>
> **No firmware and no A2L comes with any of them.**

---

## 1. The model (`engine::physics`)

- **The cylinder:** one cylinder's closed cycle, worked out degree by degree.
  - Ignition delay: Hardenberg and Hase.
  - Heat release: two Wiebe functions, premixed and diffusion, split as Watson does.
  - Heat lost to the walls: Woschni.
  - It gives the peak pressure, where it comes and the steepest rise.
  - It gives the pressure and temperature at the end of compression with no fuel: what
    the boost and the compression ratio give before anything burns.
  - It gives CA10, CA50 and CA90.
- **The turbocharger:** its power balance.
  - The compressor's work for the boost there is.
  - The back pressure the turbine needs to give that work, with the temperatures before
    and after the turbine.
  - It says when the exhaust has not got the energy for the boost.
- **The balance:** brake torque and power, friction (Chen and Flynn), pumping, efficiency,
  g/kWh, lambda, and where the fuel's energy goes (work, walls, exhaust, friction,
  pumping).
- **What changes slowly:**
  - the coolant, with its thermostat, radiator and fan;
  - the oil's temperature and pressure (pump, viscosity, relief valve);
  - the turbine housing;
  - what the two exhaust temperature sensors would read, with their lags.

**What the numbers rest on:**

- The A17DTJ's bore, stroke and compression ratio are published.
- The rest is assumed: the rod, the valve events, the efficiencies, the thermal masses and
  the oil circuit.
- **One constant is fitted:** the heat the exhaust ports take.
  - With it, the temperature after the turbine meets the car's first exhaust sensor on
    average over eight full-load bands from 1500 to 4500 rpm.
  - Each band is within −66…+50 K, and a warm idle is 19 K over.
  - The bands come from the car's own drives (90th percentiles).
- The car's readings place both exhaust sensors after the turbine: at idle the second
  reads 23 K over the first, and under load it reads 3–80 K under it.
- The ECU measures no cylinder pressure and no oil pressure or temperature. The A17DTJ has
  an oil level switch only.

**Use it to compare two calibrations, not as the engine's own numbers.**

## 2. The firmware's own injection timing

- The model reads the main injection timing the firmware asks for: `FFFF3974` on
  AX36/AX39. AZ03 and AZ07 are not known yet, and the model assumes 4° BTDC there.
- How the firmware builds it: a base timing (four maps by speed and fuel, blended by the
  coolant) plus six corrections, limited to −45…20°.
- Raising those four base maps by 3° in a copy of the flash raises `FFFF3974` by 3°.
- With the injectors firing, the same change moves every pulse 3° earlier: 200 µs at
  2500 rpm [MED].
- The other timing chain (`FFFF1D8C`) is taken only in one mode. Raising its map moves
  neither the timing nor the pulses at full load [MED].

## 3. Feeding the firmware its temperatures

- Asked to, the model gives the firmware the coolant and the two exhaust temperatures it
  computes, instead of the sensors as set, so the firmware's protections act on them.
- With 40 °C outside, the model's first exhaust sensor reaches 640–653 °C at full pedal
  from 3500 to 4100 rpm. That is where the firmware's fuel limit by exhaust temperature
  begins.

## 4. Where to see it

- **Window:** an "Engine physics" panel under the plants, with a check box that feeds the
  ECU its temperatures.
- **Android:** the same as a card on the engine screen.
- **`sh705x plant`:** the model at the end of the run.
- **MCP:** `engine_physics` and `set_physics_feed`.
- **`injection-scenarios`:** `--physics`, `--feed-sensors` and `--ambient`.
  - `scenario` prints the whole model.
  - `dyno` adds a second table: the firmware's timing, peak pressure, CA50, the
    temperature before the turbine and EGT1, back pressure, lambda, g/kWh, efficiency, and
    the model's torque against the firmware's.
  - `accel` adds thirteen columns.
  - Where the injectors fire (the private build), `scenario` also gives each injector's
    main pulse in crank degrees.

## 5. Also

- **`--sensor key=value`** in `scenario`, `grid` and `dyno`, as `accel` already had. A
  barometer given there is where the manifold rests with no boost.
  - `--sensor baro=70` puts the car at altitude.
  - At full pedal in 4th, 2200–3000 rpm, that takes the torque from 209–233 to
    181–190 N·m and the boost setpoint from 201–229 to 140–152 kPa.
- **`sh705x a2l ... <flash.bin>`** prints each object's values from an image: its axes,
  then a row of cells per point of the second axis.

## 6. Upgrading

Install the APK over 0.6.0. The Windows programs need nothing but the zip.
