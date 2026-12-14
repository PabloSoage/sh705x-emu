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

/// Writes the C for `d` and builds it into `out_so`, for the machine it runs on
/// (`-march=native`). Returns a one-line report.
pub fn build_shared_library(d: &Discovery, out_so: &Path) -> Result<String, String> {
    let clang = clang()?;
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
                    cmd.current_dir(work_dir).args(["-O2", "-march=native"]);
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
        .args(["-shared", "-O2", "-march=native", "-o"])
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
