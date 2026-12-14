//! Builds the generated C into a shared library with clang, one process per file.

use std::path::{Path, PathBuf};
use std::process::Command;
use std::time::Instant;

use crate::discover::Discovery;
use crate::emit_sh2e;

/// Where clang is: `SH705X_CLANG` if set, else `clang` on the PATH, else (Windows) the
/// LLVM installer's default folder.
pub fn clang() -> Result<PathBuf, String> {
    if let Some(p) = std::env::var_os("SH705X_CLANG") {
        return Ok(PathBuf::from(p));
    }
    let works = |p: &Path| {
        Command::new(p)
            .arg("--version")
            .output()
            .is_ok_and(|o| o.status.success())
    };
    let on_path = PathBuf::from("clang");
    if works(&on_path) {
        return Ok(on_path);
    }
    if cfg!(windows) {
        let llvm = PathBuf::from(r"C:\Program Files\LLVM\bin\clang.exe");
        if works(&llvm) {
            return Ok(llvm);
        }
    }
    Err("clang not found: install LLVM, put clang on the PATH or set SH705X_CLANG".into())
}

/// What a library is built for.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// The machine it is built on, with all its instructions (`-march=native`).
    Host,
    /// An Android phone (64-bit ARM), with the NDK's clang.
    AndroidArm64,
    /// Android on x86-64 (the emulator, Chromebooks), with the NDK's clang.
    AndroidX86_64,
}

/// The oldest Android the app runs on (its `minSdk`): the NDK's libraries for it.
const ANDROID_API: u32 = 26;

impl Target {
    /// `host`, `android-arm64` or `android-x86_64`.
    pub fn parse(s: &str) -> Result<Self, String> {
        match s {
            "host" => Ok(Self::Host),
            "android-arm64" => Ok(Self::AndroidArm64),
            "android-x86_64" => Ok(Self::AndroidX86_64),
            _ => Err(format!(
                "unknown target '{s}': host, android-arm64 or android-x86_64"
            )),
        }
    }

    /// clang, and the flags that choose the target.
    fn compiler(self) -> Result<(PathBuf, Vec<String>), String> {
        let triple = match self {
            Self::Host => return Ok((clang()?, vec!["-march=native".into()])),
            Self::AndroidArm64 => "aarch64-linux-android",
            Self::AndroidX86_64 => "x86_64-linux-android",
        };
        Ok((
            ndk_clang()?,
            vec![format!("--target={triple}{ANDROID_API}"), "-fPIC".into()],
        ))
    }
}

/// The NDK's clang: from `ANDROID_NDK_HOME` or `ANDROID_NDK_ROOT`, else the newest NDK in
/// the SDK (`ANDROID_HOME`, `ANDROID_SDK_ROOT`, or where Android Studio puts it).
pub fn ndk_clang() -> Result<PathBuf, String> {
    let env = |k: &str| std::env::var_os(k).map(PathBuf::from);
    let ndk = match env("ANDROID_NDK_HOME").or_else(|| env("ANDROID_NDK_ROOT")) {
        Some(n) => n,
        None => {
            let sdk = env("ANDROID_HOME")
                .or_else(|| env("ANDROID_SDK_ROOT"))
                .or_else(|| {
                    if cfg!(windows) {
                        env("LOCALAPPDATA").map(|l| l.join("Android").join("Sdk"))
                    } else if cfg!(target_os = "macos") {
                        env("HOME").map(|h| h.join("Library/Android/sdk"))
                    } else {
                        env("HOME").map(|h| h.join("Android/Sdk"))
                    }
                })
                .ok_or("no Android SDK: set ANDROID_NDK_HOME")?;
            newest_ndk(&sdk.join("ndk")).ok_or_else(|| {
                format!(
                    "no NDK in {}: install one (Android Studio, SDK Manager) or set \
                     ANDROID_NDK_HOME",
                    sdk.join("ndk").display()
                )
            })?
        }
    };
    let host = if cfg!(windows) {
        "windows-x86_64"
    } else if cfg!(target_os = "macos") {
        "darwin-x86_64"
    } else {
        "linux-x86_64"
    };
    let exe = if cfg!(windows) { "clang.exe" } else { "clang" };
    let c = ndk
        .join("toolchains/llvm/prebuilt")
        .join(host)
        .join("bin")
        .join(exe);
    if c.is_file() {
        Ok(c)
    } else {
        Err(format!("{}: not found (is it an NDK?)", c.display()))
    }
}

/// The newest NDK in `dir` (its folders are versions, `29.0.14206865`).
fn newest_ndk(dir: &Path) -> Option<PathBuf> {
    let version = |p: &Path| -> Vec<u64> {
        p.file_name()
            .and_then(|n| n.to_str())
            .map(|n| n.split('.').map(|x| x.parse().unwrap_or(0)).collect())
            .unwrap_or_default()
    };
    std::fs::read_dir(dir)
        .ok()?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.is_dir())
        .max_by_key(|p| version(p))
}

/// Writes the C for `d` and builds it into `out_so` for `target`. Returns a one-line
/// report.
pub fn build_shared_library(
    d: &Discovery,
    out_so: &Path,
    target: Target,
) -> Result<String, String> {
    let (clang, target_flags) = target.compiler()?;
    let t0 = Instant::now();
    let work_dir = out_so.with_extension("build");
    let _ = std::fs::remove_dir_all(&work_dir);
    std::fs::create_dir_all(&work_dir).map_err(|e| format!("mkdir {}: {e}", work_dir.display()))?;

    let common_h = emit_sh2e::emit_common_h(d);
    let dispatch_c = emit_sh2e::emit_dispatch_c(d);

    std::fs::write(work_dir.join("common.h"), common_h)
        .map_err(|e| format!("write common.h: {e}"))?;
    std::fs::write(work_dir.join("dispatch.c"), dispatch_c)
        .map_err(|e| format!("write dispatch.c: {e}"))?;

    let num_shards = 32.min(d.regions.len().max(1));
    let shards = emit_sh2e::emit_sh2e_shards(d, num_shards);

    let mut tu_names = Vec::with_capacity(shards.len() + 1);
    tu_names.push("dispatch".to_string());
    for (idx, src) in shards.into_iter().enumerate() {
        let name = format!("shard_{idx:02}");
        std::fs::write(work_dir.join(format!("{name}.c")), src)
            .map_err(|e| format!("write {name}.c: {e}"))?;
        tu_names.push(name);
    }

    let codegen_ms = t0.elapsed().as_millis();
    let t_clang = Instant::now();

    let threads = std::thread::available_parallelism()
        .map(|n| n.get())
        .unwrap_or(16)
        .min(32);

    let idx = std::sync::atomic::AtomicUsize::new(0);
    let results: Vec<Result<(), String>> = std::thread::scope(|s| {
        let work_dir = &work_dir;
        let tu_names = &tu_names;
        let idx = &idx;
        let clang = &clang;
        let target_flags = &target_flags;
        let mut handles = Vec::with_capacity(threads);
        for _ in 0..threads {
            handles.push(s.spawn(move || -> Result<(), String> {
                loop {
                    let i = idx.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                    if i >= tu_names.len() {
                        break;
                    }
                    let name = &tu_names[i];
                    let mut cmd = Command::new(clang);
                    cmd.current_dir(work_dir).arg("-O2").args(target_flags);
                    #[cfg(unix)]
                    cmd.arg("-fPIC");
                    let out = cmd
                        .args([
                            "-std=c11",
                            "-Wno-unused-label",
                            "-Wno-unused-variable",
                            "-c",
                            &format!("{name}.c"),
                            "-o",
                            &format!("{name}.o"),
                        ])
                        .output()
                        .map_err(|e| format!("spawn clang {name}: {e}"))?;
                    if !out.status.success() {
                        return Err(format!(
                            "clang {name}.c failed:\n{}",
                            String::from_utf8_lossy(&out.stderr)
                        ));
                    }
                }
                Ok(())
            }));
        }
        handles
            .into_iter()
            .map(|h| {
                h.join()
                    .unwrap_or_else(|_| Err("clang worker panicked".into()))
            })
            .collect()
    });

    for r in results {
        r?;
    }

    let mut link = Command::new(&clang);
    link.current_dir(&work_dir)
        .args(["-shared", "-O2"])
        .args(&target_flags)
        .arg("-o")
        .arg(out_so);
    for name in &tu_names {
        link.arg(format!("{name}.o"));
    }
    let link_out = link.output().map_err(|e| format!("link .so: {e}"))?;
    if !link_out.status.success() {
        return Err(format!(
            "clang link failed:\n{}",
            String::from_utf8_lossy(&link_out.stderr)
        ));
    }

    let clang_ms = t_clang.elapsed().as_millis();
    let report = format!(
        "{} regions ({} blocks); C in {} ms, clang ({} threads) in {} ms -> {}",
        d.regions.len(),
        d.blocks.len(),
        codegen_ms,
        threads,
        clang_ms,
        out_so.display()
    );

    let _ = std::fs::remove_dir_all(&work_dir);
    Ok(report)
}
