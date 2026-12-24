# injection-scenarios

A build-it-yourself tool that drives the emulated ECU **off idle**: it holds the firmware at
a running operating point and reads back what the firmware asks for — torque, fuel, boost
and rail pressure — so you can study those maps across rpm and pedal, compare two
calibrations, and plot a simulated dyno pull.

It is **not built into the released binaries**. The emulator's own runtime stops at idle;
this tool is kept separate and off by default so the release stays "the ECU as it is". Build
it yourself to use it.

## Why it is separate

The firmware only computes an off-idle torque/fuel path once it believes the engine is
running. The emulator has no body-control module in front of the ECU, so this tool sets the
engine-state flags a running car would carry — **engine running, fuelling enabled, in gear**
(`runner.rs`, `Addrs`) — and then sweeps the operating point. That stands in for a running
engine; it is not a bypass of any vehicle security function, and none is modelled here.

Because only those engine-state flags are held, a few operating points can still hit a
firmware fuel cut and read 0 torque / −10 mm³ (the overrun-cut sentinel): other guards in the
firmware are left to do whatever they do. The tool is for studying the maps where the
firmware fuels, not for producing a cut-free curve at every point.

## Build and run

```
# from the repository root
cargo build --release --manifest-path injection-scenarios/Cargo.toml

BIN=injection-scenarios/target/release/injection-scenarios
$BIN scenario --flash flash.bin --rpm 2500 --pedal 60 --gear 4
$BIN grid     --flash flash.bin --gear 4
$BIN dyno     --flash flash.bin --start 1400 --end 4200 --gear 4
```

`--flash` points at a flash image you own (default `./flash.bin`); no image ships here.
The RAM addresses the tool reads and sets depend on the software release, which is read from
the image (0xC0000): AX36NCLSW420 and AX39NCLSW440 share one layout; AZ07NCLNP030 and
AZ03NCLNP000 have their own. Any other release is refused instead of returning zeros.
`--compare <other.bin>` adds a second image to `grid` and `dyno` and prints the difference.

### accel: a recorded pedal with the engine free

```
$BIN accel --flash flash.bin --eeprom eeprom.bin --can 4E9:<your car's bytes>@760 \
           --gear 4 --rpm 1750 --pedal-csv pedal.csv [--watch FFFF0D50] [--watch FFFEF7EE:u8]
```

The engine speed comes from the firmware's net torque and the car's load. Two things the
firmware reads from the rest of the car decide whether it runs normally or in a reduced mode
at full load, so give them for a comparison with the car:

- `--eeprom`: an 8 KB dump of the board's serial EEPROM. Erased (no dump), the firmware takes
  a stored state of the fuel pump control as missing, sets P062A and caps fuel by a reaction
  curve (45 mm³ around 2000 rpm on AX36NCLSW420) [MED].
- `--can 4E9:…@760`: the frame another module sends every 760 ms. The firmware checks its
  last byte against the EEPROM and its calibration; without the frame it sets P160D and cuts
  the pedal to half [MED]. Its bytes are your car's, so none ship here.

With both, at full pedal in 4th at 1750 rpm and after 6 s of warm-up the AX36NCLSW420
image asks for 61 mm³ and 245 N·m; with neither, 45 mm³ and 184 N·m [MED]. `scenario`,
`grid` and `dyno` take the same two options. Their points last 450 ms, too short for those
codes to set, so there the two change the torque by 10.5 N·m at most (a full-pedal pull,
1500–3500 rpm in 4th) [MED].

`--watch ADDR` adds a column with the f32 at that RAM address (`ADDR:u8` for a byte).
`--follow t,rpm,kmh.csv` makes the crank and the road follow a recording instead of the
firmware's torque, for transients with the clutch or a gear change, which the drive train
model does not cover; `--every MS` sets the output step (100 ms).

Every command takes `--sensor key=value` (physical units, the keys of `engine::sensors`)
for a sensor read other than at its warm default. `--sensor baro=70` puts the car at
altitude: the barometer reads 70 kPa and the manifold rests there with no boost (by default
the barometer reads 98 kPa and the manifold rests at 100). On AX36NCLSW420 at full pedal in
4th, 2200–3000 rpm, that takes the torque from 209–233 N·m down to 181–190 N·m and the
boost setpoint from 201–229 kPa to 140–152 kPa [MED].

`--physics` runs the engine's physics (`engine::physics`) beside the plants and prints it:
`scenario` the whole of it, `dyno` a second table (the firmware's injection timing, peak
cylinder pressure, CA50, the temperature before the turbine and what the first exhaust
sensor reads, back pressure, lambda, g/kWh, efficiency, the model's torque against the
firmware's, the air after the compressor), `accel` sixteen more columns.
`--feed-sensors` also feeds the firmware the coolant and exhaust temperatures it computes;
`--ambient <°C>` sets the air outside (20), and `--engine-physics <name=value,...>` the
model's constants; `shaft=1` takes the boost from the turbocharger's own shaft. `accel --at
<s>:<key>=<value>` changes a sensor on the way, or a constant (`<s>:physics:<name>=<value>`):
at 1750 rpm and full pedal, `--at 2:baro=75` takes the firmware from 61 to 36 mm³ within
1.5 s [MED]. In `scenario`, `grid` and `dyno` a point is
held, so the exhaust sensors and the turbine housing are where it takes them; in `accel`
they follow with their lags. Where the injectors fire (not in this public build), `scenario`
also gives each one's main pulse in crank degrees.

At full pedal in 4th on AX36NCLSW420 the model gives 70–116 bar of peak pressure, CA50 at
11–23° after TDC, 500–705 °C before the turbine and lambda 1.31–1.79 from 1500 to 4500 rpm;
with 40 °C outside and its temperatures fed, the first exhaust sensor reaches 640–653 °C
from 3500 to 4100 rpm, where the firmware's fuel limit by exhaust temperature begins
(644 °C) [MED of the model; not measured on the car].

Every command takes `--aot <library>`: the firmware run natively, from a library that
`sh705x aot-compile` built for the same flash (see `crates/aot`). The output is the same as
without it, to the last digit; long runs (`accel`, a whole `grid`) take less time.

## What it reports

- **scenario**: one operating point — driver-demand torque, delivered/net torque, the smoke
  limiter, fuel, boost and rail setpoints, VGT duty, SCV current, EGR position, shaft power.
- **grid**: 2-D tables (torque, fuel, boost, rail) over rpm × pedal.
- **dyno**: a full-throttle pull, torque and power vs rpm.

The figures are what the **firmware computes** given the inputs; they are a study aid, not a
measurement of the car. In particular the simulated power keeps climbing past the engine's
rated ~110 CV at high rpm — the model does not capture the real high-rpm roll-off — so read
the top end as indicative only.
