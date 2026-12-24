//! The JNI bridge to `com.varuna.sh705x.Native`: one [`Live`] at a time, held here. Each
//! export runs inside `with_env`, which catches a panic before it can unwind into the
//! JVM; a JNI error becomes a `RuntimeException` on the Kotlin side.

// `#[unsafe(no_mangle)]` is how the JVM finds each export by name; nothing else here is
// unsafe.
#![allow(unsafe_code)]

use crate::{Live, Order, lock, traces};
use jni::errors::ThrowRuntimeExAndDefault;
use jni::objects::{JByteArray, JClass, JDoubleArray, JString};
use jni::refs::Reference;
use jni::sys::{jboolean, jdouble, jint, jstring};
use jni::{EnvUnowned, Outcome};
use session::PlantMode;
use session::dtcs::read_texts;
use session::names::{read_labels, read_profiles};
use std::sync::Mutex;

/// The ECU the app is running, if any.
static LIVE: Mutex<Option<Live>> = Mutex::new(None);

/// Sends `o` to the running ECU, if there is one.
fn send(o: Order) {
    if let Some(l) = lock(&LIVE).as_ref() {
        l.send(o);
    }
}

/// Runs `f` with the JNI environment and returns its string to Java (null on a failure).
fn string<'l>(
    env: &mut EnvUnowned<'l>,
    f: impl FnOnce(&mut jni::Env<'l>) -> jni::errors::Result<String>,
) -> jstring {
    let o = env.with_env(|env| -> jni::errors::Result<jstring> {
        let s = f(env)?;
        Ok(env.new_string(s)?.into_raw())
    });
    match o.into_outcome() {
        Outcome::Ok(s) => s,
        _ => std::ptr::null_mut(),
    }
}

/// Runs `f` with the JNI environment, for an export that returns nothing.
fn unit<'l>(
    env: &mut EnvUnowned<'l>,
    f: impl FnOnce(&mut jni::Env<'l>) -> jni::errors::Result<()>,
) {
    env.with_env(f).resolve::<ThrowRuntimeExAndDefault>()
}

/// Powers on an ECU on `flash` and `eeprom` (null for none), with the native library at
/// `aot` (null for none), replacing the one running:
/// an empty string, or what is wrong with the images.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_open<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    flash: JByteArray<'l>,
    eeprom: JByteArray<'l>,
    aot: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let flash = env.convert_byte_array(&flash)?;
        let eeprom = if eeprom.is_null() {
            None
        } else {
            Some(env.convert_byte_array(&eeprom)?)
        };
        let aot = if aot.is_null() {
            None
        } else {
            Some(std::path::PathBuf::from(aot.try_to_string(env)?))
        };
        let mut live = lock(&LIVE);
        // The one running ends before the next one starts.
        *live = None;
        Ok(
            match Live::open(&flash, eeprom.as_deref(), aot.as_deref()) {
                Ok(l) => {
                    *live = Some(l);
                    String::new()
                }
                Err(e) => e,
            },
        )
    })
}

/// Ends the running ECU.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_close<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) {
    unit(&mut env, |_| {
        *lock(&LIVE) = None;
        Ok(())
    })
}

/// The traces, one per line: name, a tab, unit.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_traces<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| Ok(traces()))
}

/// [`Live::frame`]; empty with no ECU running.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_frame<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    window_us: jdouble,
    columns: jint,
) -> JDoubleArray<'l> {
    env.with_env(|env| -> jni::errors::Result<JDoubleArray<'l>> {
        let f = lock(&LIVE)
            .as_ref()
            .map(|l| l.frame(window_us, columns.max(1) as usize))
            .unwrap_or_default();
        let a = env.new_double_array(f.len())?;
        a.set_region(env, 0, &f)?;
        Ok(a)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// Why the ECU last stopped other than by being paused, or an empty string.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_stop<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .and_then(|l| l.status().stop)
            .unwrap_or_default())
    })
}

/// Runs or pauses.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_run<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    run: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::Run(run));
        Ok(())
    })
}

/// ECU time per wall-clock time.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_speed<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    speed: jdouble,
) {
    unit(&mut env, |_| {
        send(Order::Speed(speed));
        Ok(())
    })
}

/// The engine speed, rpm.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_rpm<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    rpm: jdouble,
) {
    unit(&mut env, |_| {
        send(Order::Rpm(rpm));
        Ok(())
    })
}

/// A sensor by key, in physical units.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sensor<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    key: JString<'l>,
    value: jdouble,
) {
    unit(&mut env, |env| {
        let key = key.try_to_string(env)?;
        send(Order::Sensor(key, value));
        Ok(())
    })
}

/// The plants: 0 off, 1 held, 2 turning on the firmware's torque.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_plants<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    mode: jint,
) {
    unit(&mut env, |_| {
        send(Order::Plants(match mode {
            1 => PlantMode::Held,
            2 => PlantMode::Turning,
            _ => PlantMode::Off,
        }));
        Ok(())
    })
}

/// The engine's physics beside the plants, as lines of text; empty with the plants off.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_physics<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.status().physics.join("\n"))
            .unwrap_or_default())
    })
}

/// The last cycle's cylinder pressure, as [`crate::curve_text`] writes it; empty with the
/// plants off.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_physicsCurve<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.status().curve)
            .unwrap_or_default())
    })
}

/// Takes the boost from the turbocharger's own shaft, with its inertia, or from the car's
/// readings again.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_physicsShaft<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::Physics(format!("shaft={}", on as u8)));
        Ok(())
    })
}

/// Feeds the firmware the coolant and exhaust temperatures of the engine's physics, or
/// gives it back the sensors as set.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_physicsFeed<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::PhysicsFeed(on));
        Ok(())
    })
}

/// All sensors and the speed at once: ignition on and still, or idling.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_preset<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    idle: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::Preset(idle));
        Ok(())
    })
}

/// Paused, runs to the next tooth position (6°).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_nextTooth<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) {
    unit(&mut env, |_| {
        send(Order::NextTooth);
        Ok(())
    })
}

/// Paused, runs to the next edge on the input pins.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_nextEdge<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) {
    unit(&mut env, |_| {
        send(Order::NextEdge);
        Ok(())
    })
}

/// Traces the maps the firmware reads, or stops.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_traceMaps<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::TraceMaps(on));
        Ok(())
    })
}

/// Stops at the next lookup of the map `desc`, or no longer (negative).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_breakOnMap<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) {
    unit(&mut env, |_| {
        send(Order::BreakOnMap((desc >= 0).then_some(desc as u32)));
        Ok(())
    })
}

/// How the map trace stands, in one line; empty while the maps are not traced.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_mapsStatus<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(Live::maps_status)
            .unwrap_or_default())
    })
}

/// [`Live::map_list`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_mapList<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    filter: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let f = filter.try_to_string(env)?;
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.map_list(&f))
            .unwrap_or_default())
    })
}

/// [`Live::map_data`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_mapData<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) -> JDoubleArray<'l> {
    env.with_env(|env| -> jni::errors::Result<JDoubleArray<'l>> {
        let d = lock(&LIVE)
            .as_ref()
            .map(|l| l.map_data(desc as u32))
            .unwrap_or_default();
        let a = env.new_double_array(d.len())?;
        a.set_region(env, 0, &d)?;
        Ok(a)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// [`Live::map_text`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_mapText<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.map_text(desc as u32))
            .unwrap_or_default())
    })
}

/// [`Live::map_sources`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_mapSources<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.map_sources(desc as u32))
            .unwrap_or_default())
    })
}

/// Names the variables the maps read by moving the sensors.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_nameSensors<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) {
    unit(&mut env, |_| {
        send(Order::NameVariables(None));
        Ok(())
    })
}

/// The profiles in an opendash profile file, one name per line.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_profileNames<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let t = text.try_to_string(env)?;
        Ok(read_profiles(&t)
            .iter()
            .map(|p| p.name.clone())
            .collect::<Vec<_>>()
            .join("\n"))
    })
}

/// Names the variables from profile `index` of an opendash profile file (and the
/// sensors).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_nameFromProfile<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
    index: jint,
) {
    unit(&mut env, |env| {
        let t = text.try_to_string(env)?;
        if let Some(p) = read_profiles(&t).into_iter().nth(index.max(0) as usize) {
            send(Order::NameVariables(Some(p)));
        }
        Ok(())
    })
}

/// Adds the map labels in a label file (transferred-tags format); returns how many.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_labelMaps<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jint {
    env.with_env(|env| -> jni::errors::Result<jint> {
        let t = text.try_to_string(env)?;
        if session::names::is_a2l(&t) {
            let a = session::names::read_a2l(&t);
            let n = (a.vars.len() + a.data.len()) as jint;
            send(Order::ImportA2l(a));
            return Ok(n);
        }
        let l = read_labels(&t);
        let n = l.len() as jint;
        send(Order::LabelMaps(l));
        Ok(n)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// The fault codes in one line; empty while they are not traced or not known.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_codesStatus<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(Live::codes_status)
            .unwrap_or_default())
    })
}

/// [`Live::code_list`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_codeList<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    filter: JString<'l>,
    failing: jboolean,
    disabled: jboolean,
) -> jstring {
    string(&mut env, |env| {
        let f = filter.try_to_string(env)?;
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.code_list(&f, failing, disabled))
            .unwrap_or_default())
    })
}

/// [`Live::code_text`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_codeText<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    index: jint,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.code_text(index.max(0) as u16))
            .unwrap_or_default())
    })
}

/// [`Live::code_maps`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_codeMaps<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    index: jint,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.code_maps(index.max(0) as u16))
            .unwrap_or_default())
    })
}

/// Stops at the next test of fault code `index`, or no longer (negative).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_breakOnTest<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    index: jint,
) {
    unit(&mut env, |_| {
        send(Order::BreakOnTest((index >= 0).then_some(index as u16)));
        Ok(())
    })
}

/// Asks the ECU for its confirmed and pending codes.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_readCodes<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) {
    unit(&mut env, |_| {
        send(Order::ReadCodes);
        Ok(())
    })
}

/// Adds code descriptions from a file (a code, then its text, per line); returns how many.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_describeCodes<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jint {
    env.with_env(|env| -> jni::errors::Result<jint> {
        let t = read_texts(&text.try_to_string(env)?);
        let n = t.len() as jint;
        send(Order::DescribeCodes(t));
        Ok(n)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// Watches the pins as waveforms (the oscilloscope), or stops.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_scopePins<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::ScopePins(on));
        Ok(())
    })
}

/// The oscilloscope's channels, one name per line.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_oscChannels<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| Ok(Live::osc_channels()))
}

/// [`Live::osc_frame`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_oscFrame<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    span_us: jdouble,
    trigger: jint,
    rising: jboolean,
    pre: jdouble,
    mask: jint,
) -> JDoubleArray<'l> {
    env.with_env(|env| -> jni::errors::Result<JDoubleArray<'l>> {
        let f = lock(&LIVE)
            .as_ref()
            .map(|l| l.osc_frame(span_us, trigger.max(0) as usize, rising, pre, mask as u32))
            .unwrap_or_default();
        let a = env.new_double_array(f.len())?;
        a.set_region(env, 0, &f)?;
        Ok(a)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// The plugins running ([`Live::plugins_text`]); empty with no ECU running.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginsText<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(Live::plugins_text)
            .unwrap_or_default())
    })
}

/// Loads the plugins the library in `dir` loads at power-on: what could not be read.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginsLoadEnabled<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let dir = dir.try_to_string(env)?;
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| l.load_enabled(&dir))
            .unwrap_or_default())
    })
}

/// Loads the installed plugin `file` now: empty, or why not.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginLoad<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    file: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let (dir, file) = (dir.try_to_string(env)?, file.try_to_string(env)?);
        Ok(match crate::plugins::read(&dir, &file) {
            Ok(w) => {
                send(Order::LoadPlugin(w, file));
                String::new()
            }
            Err(e) => e,
        })
    })
}

/// Unloads the running plugin at `index`.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginUnload<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    index: jint,
) {
    unit(&mut env, |_| {
        send(Order::UnloadPlugin(index.max(0) as usize));
        Ok(())
    })
}

/// The plugins installed in `dir` ([`crate::plugins::installed`]).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginsInstalled<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        Ok(crate::plugins::installed(&dir.try_to_string(env)?))
    })
}

/// Installs `wasm` as `file` in `dir`: what happened.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginAdd<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    file: JString<'l>,
    wasm: JByteArray<'l>,
) -> jstring {
    string(&mut env, |env| {
        let (dir, file) = (dir.try_to_string(env)?, file.try_to_string(env)?);
        let wasm = env.convert_byte_array(&wasm)?;
        Ok(crate::plugins::add(&dir, &file, &wasm))
    })
}

/// Removes `file` from `dir`: empty, or what went wrong.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginRemove<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    file: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let (dir, file) = (dir.try_to_string(env)?, file.try_to_string(env)?);
        Ok(crate::plugins::remove(&dir, &file))
    })
}

/// Loads `file` at power-on, or not: empty, or what went wrong.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_pluginEnable<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    file: JString<'l>,
    on: jboolean,
) -> jstring {
    string(&mut env, |env| {
        let (dir, file) = (dir.try_to_string(env)?, file.try_to_string(env)?);
        Ok(crate::plugins::set_enabled(&dir, &file, on))
    })
}

/// The sources in `dir`, without their tokens ([`crate::plugins::sources`]).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sourcesList<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        Ok(crate::plugins::sources(&dir.try_to_string(env)?))
    })
}

/// Adds a source to `dir`: empty, or what is wrong with it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sourceAdd<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    name: JString<'l>,
    kind: JString<'l>,
    location: JString<'l>,
    reference: JString<'l>,
    token: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        Ok(crate::plugins::add_source(
            &dir.try_to_string(env)?,
            &name.try_to_string(env)?,
            &kind.try_to_string(env)?,
            &location.try_to_string(env)?,
            &reference.try_to_string(env)?,
            &token.try_to_string(env)?,
        ))
    })
}

/// Removes source `index` from `dir`: empty, or what went wrong.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sourceRemove<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    index: jint,
) -> jstring {
    string(&mut env, |env| {
        Ok(crate::plugins::remove_source(
            &dir.try_to_string(env)?,
            index.max(0) as usize,
        ))
    })
}

/// Source `index`'s plugins ([`crate::plugins::index`]). Goes to the network.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sourceIndex<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    index: jint,
) -> jstring {
    string(&mut env, |env| {
        Ok(crate::plugins::index(
            &dir.try_to_string(env)?,
            index.max(0) as usize,
        ))
    })
}

/// Installs `file` from source `index` into `dir`: what happened. Goes to the network.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_sourceInstall<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    dir: JString<'l>,
    index: jint,
    file: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let dir = dir.try_to_string(env)?;
        let file = file.try_to_string(env)?;
        Ok(crate::plugins::install(&dir, index.max(0) as usize, &file))
    })
}

/// Paused, executes `count` instructions (breakpoints still stop it).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_step<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    count: jint,
) {
    unit(&mut env, |_| {
        send(Order::Step(count.max(1) as u64));
        Ok(())
    })
}

/// Replaces the PC breakpoints with the hex addresses in `text`: an empty string, or
/// what is wrong with them.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_breakpoints<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let t = text.try_to_string(env)?;
        Ok(match crate::debug::parse_addresses(&t) {
            Ok(mut b) => {
                b.iter_mut().for_each(|a| *a &= !1);
                b.sort_unstable();
                b.dedup();
                send(Order::Breakpoints(b));
                String::new()
            }
            Err(e) => e,
        })
    })
}

/// Shows memory from the hex address in `text`: an empty string, or what is wrong with it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_memoryAt<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let t = text.try_to_string(env)?;
        Ok(match crate::debug::parse_addresses(&t).as_deref() {
            Ok([a]) => {
                send(Order::Memory(*a));
                String::new()
            }
            Ok(_) => "one address".into(),
            Err(e) => e.clone(),
        })
    })
}

/// Shows the code from the hex address in `text`, or follows the PC if it is empty: an
/// empty string, or what is wrong with it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_codeAt<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    text: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let t = text.try_to_string(env)?;
        Ok(match crate::debug::parse_addresses(&t).as_deref() {
            Ok([]) => {
                send(Order::CodeAt(None));
                String::new()
            }
            Ok([a]) => {
                send(Order::CodeAt(Some(*a)));
                String::new()
            }
            Ok(_) => "one address".into(),
            Err(e) => e.clone(),
        })
    })
}

/// Sends an ELM327 command line over the emulated bus; the answer shows in the console.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_elm<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    line: JString<'l>,
) {
    unit(&mut env, |env| {
        let l = line.try_to_string(env)?;
        if !l.trim().is_empty() {
            send(Order::Elm(l.trim().to_string()));
        }
        Ok(())
    })
}

/// The debug tab is open (the bus logged, the view published) or closed.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_debug<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::Debug(on));
        Ok(())
    })
}

/// [`Live::debug_text`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_debugView<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(Live::debug_text)
            .unwrap_or_default())
    })
}

/// [`Live::set_cell`]: map `desc`'s cell (`i`, `j`) to the value in `text`.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_setCell<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
    i: jint,
    j: jint,
    text: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let t = text.try_to_string(env)?;
        Ok(lock(&LIVE).as_ref().map_or("not powered on".into(), |l| {
            l.set_cell(desc as u32, i.max(0) as usize, j.max(0) as usize, &t)
        }))
    })
}

/// [`Live::revert_map`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_revertMap<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map_or("not powered on".into(), |l| l.revert_map(desc as u32)))
    })
}

/// [`Live::cells_edited`] of map `desc`, or with `desc` -1 [`Live::maps_edited`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_edited<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    desc: jint,
) -> jint {
    env.with_env(|_| -> jni::errors::Result<jint> {
        Ok(lock(&LIVE).as_ref().map_or(0, |l| {
            if desc < 0 {
                l.maps_edited()
            } else {
                l.cells_edited(desc as u32)
            }
        }) as jint)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// [`Live::edited_flash`]; empty if nothing runs.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_editedFlash<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> JByteArray<'l> {
    env.with_env(|env| -> jni::errors::Result<JByteArray<'l>> {
        let f = lock(&LIVE)
            .as_ref()
            .map(Live::edited_flash)
            .unwrap_or_default();
        env.byte_array_from_slice(&f)
    })
    .resolve::<ThrowRuntimeExAndDefault>()
}

/// [`Live::compare_with`] the flash `bytes` read from `name`.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_compareWith<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    name: JString<'l>,
    bytes: JByteArray<'l>,
) -> jstring {
    string(&mut env, |env| {
        let n = name.try_to_string(env)?;
        let b = env.convert_byte_array(&bytes)?;
        Ok(lock(&LIVE)
            .as_ref()
            .map_or("not powered on".into(), |l| l.compare_with(&n, b)))
    })
}

/// [`Live::compared`].
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_compared<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE).as_ref().map(Live::compared).unwrap_or_default())
    })
}

/// Sets A/D input `channel` to `code` (0 to 1023).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_adc<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    channel: jint,
    code: jint,
) {
    unit(&mut env, |_| {
        if (0..32).contains(&channel) {
            send(Order::Adc(channel as usize, code.clamp(0, 1023) as u16));
        }
        Ok(())
    })
}

/// The 32 A/D codes, a line each; then a line with flat out (1/0), and one with the
/// drive's time and length in seconds (empty without a drive).
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_inputs<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
) -> jstring {
    string(&mut env, |_| {
        Ok(lock(&LIVE)
            .as_ref()
            .map(|l| {
                let s = l.status();
                let mut out: Vec<String> = s.adc.iter().map(u16::to_string).collect();
                out.push(u8::from(s.flat_out).to_string());
                // Past its end the drive holds its last moment.
                out.push(
                    s.drive
                        .map_or(String::new(), |(t, n)| format!("{:.1}\t{n:.1}", t.min(n))),
                );
                out.join("\n")
            })
            .unwrap_or_default())
    })
}

/// Runs flat out, or follows the wall clock at the speed set.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_flatOut<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    on: jboolean,
) {
    unit(&mut env, |_| {
        send(Order::FlatOut(on));
        Ok(())
    })
}

/// Puts the recorded drive in `csv` (as `sh705x-gui --drive` reads it) on the inputs and
/// runs: an empty string, or what is wrong with it.
#[unsafe(no_mangle)]
pub extern "system" fn Java_com_varuna_sh705x_Native_drive<'l>(
    mut env: EnvUnowned<'l>,
    _class: JClass<'l>,
    csv: JString<'l>,
) -> jstring {
    string(&mut env, |env| {
        let text = csv.try_to_string(env)?;
        Ok(match session::drive::Drive::read(&text) {
            Ok(d) => {
                // The plants hold the drive's engine speed (Session::start_drive).
                send(Order::Drive(d));
                send(Order::Run(true));
                String::new()
            }
            Err(e) => e,
        })
    })
}
