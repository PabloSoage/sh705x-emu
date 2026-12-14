//! The interface between the generated C and Rust, and the loader of the shared library.

use std::ffi::c_void;
use std::path::Path;

/// Why the native code returned.
/// It reached the instruction limit or the next chip event, or must stop for the chip:
/// the caller runs the interpreter up to the event.
pub const EXIT_LIMIT: u32 = 0;
/// The next PC has no native code.
pub const EXIT_DISPATCH: u32 = 1;
/// The instruction at the PC must run in the interpreter.
pub const EXIT_INTERP: u32 = 2;

/// Bumped whenever [`AotCpu`], [`AotHost`] or the generated code's contract changes, so a
/// library built by an older emitter is refused instead of misread.
pub const ABI_VERSION: u32 = 2;

/// RAM bytes per entry of the hold map: a store into a line with a held byte goes through
/// the chip, which keeps the held value.
pub const HOLD_LINE: usize = 64;

/// The CPU state the native code works on.
#[repr(C)]
#[derive(Clone, Copy)]
pub struct AotCpu {
    pub r: [u32; 16],
    pub sr: u32,
    pub gbr: u32,
    pub vbr: u32,
    pub mach: u32,
    pub macl: u32,
    pub pr: u32,
    pub pc: u32,
    pub fr: [u32; 16],
    pub fpul: u32,
    pub fpscr: u32,
    pub instructions: u64,
    pub cycles: u64,
    pub irq_block: u8,
    pub sleeping: u8,
    pub address_errors: u8,
    pub _pad: [u8; 5],
}

/// Reads `size` bytes at an address that is neither RAM nor flash (or RAM the fast path
/// may not touch), through the chip, as the interpreter would at cycle `now`.
pub type MemReadFn = unsafe extern "C" fn(*mut AotHost, u32, u32, u64) -> u32;
/// Writes through the chip, as [`MemReadFn`] reads.
pub type MemWriteFn = unsafe extern "C" fn(*mut AotHost, u32, u32, u64, u32);
/// Runs an FPU arithmetic instruction with the core's own code; non-zero when it raises
/// an FPU exception (nothing is changed then).
pub type FpuOpFn = unsafe extern "C" fn(*mut AotHost, *mut AotCpu, u8, u16) -> u32;

/// What the native code sees of the host.
#[repr(C)]
pub struct AotHost {
    pub rom: *const u8,
    pub ram: *mut u8,
    pub fn_table: *const *const c_void,
    /// One byte per [`HOLD_LINE`] bytes of RAM, non-zero where a byte is held.
    pub hold: *const u8,
    pub next_event: u64,
    pub end_insns: u64,
    pub exit_reason: u32,
    /// Set by a chip access after which the interpreter must take over: a request is
    /// pending, or the next event came closer.
    pub io_stop: u32,
    /// The runtime's own state, for the callbacks.
    pub ctx: *mut c_void,
    pub fpu_op: FpuOpFn,
    pub mem_read: MemReadFn,
    pub mem_write: MemWriteFn,
}

type InitFnTableFn = unsafe extern "C" fn(*mut *const c_void, usize);
type RunFn = unsafe extern "C" fn(*mut AotCpu, *mut AotHost);
type U64Fn = unsafe extern "C" fn() -> u64;
type U32Fn = unsafe extern "C" fn() -> u32;

/// A loaded library: its entry points and what it was built for.
pub struct AotLibrary {
    handle: *mut c_void,
    pub init_fn_table: InitFnTableFn,
    pub run: RunFn,
    /// The FNV-1a hash of the flash the library was compiled from.
    pub rom_hash: u64,
}

// The handle and the function pointers are plain addresses into a library that stays
// loaded as long as this value lives.
unsafe impl Send for AotLibrary {}

#[cfg(windows)]
unsafe extern "system" {
    fn LoadLibraryW(name: *const u16) -> *mut c_void;
    fn GetProcAddress(module: *mut c_void, name: *const u8) -> *mut c_void;
    fn FreeLibrary(module: *mut c_void) -> i32;
    fn GetLastError() -> u32;
}

#[cfg(unix)]
fn open(path: &Path) -> Result<*mut c_void, String> {
    use std::os::unix::ffi::OsStrExt;
    let c = std::ffi::CString::new(path.as_os_str().as_bytes())
        .map_err(|e| format!("{}: {e}", path.display()))?;
    let h = unsafe { libc::dlopen(c.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
    if h.is_null() {
        let p = unsafe { libc::dlerror() };
        let err = if p.is_null() {
            "unknown error".to_string()
        } else {
            unsafe { std::ffi::CStr::from_ptr(p) }
                .to_string_lossy()
                .into_owned()
        };
        return Err(format!("{}: {err}", path.display()));
    }
    Ok(h)
}

#[cfg(unix)]
fn symbol(h: *mut c_void, name: &str) -> *mut c_void {
    let c = std::ffi::CString::new(name).expect("symbol names have no NUL");
    unsafe { libc::dlsym(h, c.as_ptr()) }
}

#[cfg(unix)]
fn close(h: *mut c_void) {
    unsafe { libc::dlclose(h) };
}

#[cfg(windows)]
fn open(path: &Path) -> Result<*mut c_void, String> {
    use std::os::windows::ffi::OsStrExt;
    let wide: Vec<u16> = path.as_os_str().encode_wide().chain([0]).collect();
    let h = unsafe { LoadLibraryW(wide.as_ptr()) };
    if h.is_null() {
        let code = unsafe { GetLastError() };
        return Err(format!("{}: LoadLibrary error {code}", path.display()));
    }
    Ok(h)
}

#[cfg(windows)]
fn symbol(h: *mut c_void, name: &str) -> *mut c_void {
    let mut c = name.as_bytes().to_vec();
    c.push(0);
    unsafe { GetProcAddress(h, c.as_ptr()) }
}

#[cfg(windows)]
fn close(h: *mut c_void) {
    unsafe { FreeLibrary(h) };
}

impl AotLibrary {
    /// Loads a library built by this crate, refusing one from another emitter version.
    pub fn load(path: &Path) -> Result<Self, String> {
        let handle = open(path)?;
        let lib = Self::resolve(handle, path);
        if lib.is_err() {
            close(handle);
        }
        lib
    }

    fn resolve(handle: *mut c_void, path: &Path) -> Result<Self, String> {
        let get = |name: &str| {
            let p = symbol(handle, name);
            if p.is_null() {
                Err(format!(
                    "{}: no symbol {name}; not a library built by sh705x aot-compile",
                    path.display()
                ))
            } else {
                Ok(p)
            }
        };
        // SAFETY: the symbols are the functions the emitter writes, with these types.
        let abi: U32Fn = unsafe { std::mem::transmute(get("aot_abi_version")?) };
        let version = unsafe { abi() };
        if version != ABI_VERSION {
            return Err(format!(
                "{}: built for interface {version}, this emulator speaks {ABI_VERSION}; \
                 compile it again",
                path.display()
            ));
        }
        let hash: U64Fn = unsafe { std::mem::transmute(get("aot_rom_hash")?) };
        Ok(Self {
            handle,
            init_fn_table: unsafe {
                std::mem::transmute::<*mut c_void, InitFnTableFn>(get("aot_init_fn_table")?)
            },
            run: unsafe { std::mem::transmute::<*mut c_void, RunFn>(get("aot_sh2e_run")?) },
            rom_hash: unsafe { hash() },
        })
    }
}

impl Drop for AotLibrary {
    fn drop(&mut self) {
        close(self.handle);
    }
}

/// FNV-1a over the flash image: what a library records, and what it is checked against.
pub fn rom_hash(rom: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in rom {
        h ^= u64::from(b);
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}
