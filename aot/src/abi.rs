//! C99 <-> Rust ABI and dynamic loader for `sh705x-aot`.

use std::ffi::{CString, c_void};
use std::path::Path;

pub const EXIT_LIMIT: u32 = 0;
pub const EXIT_DISPATCH: u32 = 1;
pub const EXIT_INTERP: u32 = 2;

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

#[repr(C)]
pub struct AotHost {
    pub rom: *const u8,
    pub ram: *mut u8,
    pub fn_table: *const *const c_void,
    pub next_event: u64,
    pub end_insns: u64,
    pub exit_reason: u32,
    pub _pad: u32,
    pub fpu_op: unsafe extern "C" fn(*mut AotCpu, u8, u16) -> u32,
}

pub type InitFnTableFn = unsafe extern "C" fn(*mut *const c_void, usize);
pub type Sh2eRunFn = unsafe extern "C" fn(*mut AotCpu, *mut AotHost);

pub struct AotLibrary {
    handle: *mut c_void,
    pub init_fn_table: InitFnTableFn,
    pub sh2e_run: Sh2eRunFn,
}

unsafe impl Send for AotLibrary {}
unsafe impl Sync for AotLibrary {}

#[cfg(windows)]
unsafe extern "system" {
    fn LoadLibraryA(lpLibFileName: *const i8) -> *mut c_void;
    fn GetProcAddress(hModule: *mut c_void, lpProcName: *const i8) -> *mut c_void;
    fn FreeLibrary(hLibModule: *mut c_void) -> i32;
}

impl AotLibrary {
    #[cfg(unix)]
    pub fn load(path: &Path) -> Result<Self, String> {
        let c_path = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|e| format!("invalid path: {e}"))?;
        let handle = unsafe { libc::dlopen(c_path.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if handle.is_null() {
            let err = unsafe {
                let p = libc::dlerror();
                if p.is_null() {
                    "unknown dlopen error".to_string()
                } else {
                    std::ffi::CStr::from_ptr(p).to_string_lossy().into_owned()
                }
            };
            return Err(format!("dlopen {}: {err}", path.display()));
        }

        let sym = |name: &str| -> Result<*mut c_void, String> {
            let cs = CString::new(name).unwrap();
            let p = unsafe { libc::dlsym(handle, cs.as_ptr()) };
            if p.is_null() {
                Err(format!("missing symbol {name}"))
            } else {
                Ok(p)
            }
        };

        let init_fn_table = unsafe { std::mem::transmute::<*mut c_void, InitFnTableFn>(sym("aot_init_fn_table")?) };
        let sh2e_run = unsafe { std::mem::transmute::<*mut c_void, Sh2eRunFn>(sym("aot_sh2e_run")?) };

        Ok(Self {
            handle,
            init_fn_table,
            sh2e_run,
        })
    }

    #[cfg(windows)]
    pub fn load(path: &Path) -> Result<Self, String> {
        let c_path = CString::new(path.to_string_lossy().as_bytes())
            .map_err(|e| format!("invalid path: {e}"))?;
        let handle = unsafe { LoadLibraryA(c_path.as_ptr().cast()) };
        if handle.is_null() {
            return Err(format!("LoadLibraryA {} failed", path.display()));
        }

        let sym = |name: &str| -> Result<*mut c_void, String> {
            let cs = CString::new(name).unwrap();
            let p = unsafe { GetProcAddress(handle, cs.as_ptr().cast()) };
            if p.is_null() {
                Err(format!("missing symbol {name}"))
            } else {
                Ok(p)
            }
        };

        let init_fn_table = unsafe { std::mem::transmute::<*mut c_void, InitFnTableFn>(sym("aot_init_fn_table")?) };
        let sh2e_run = unsafe { std::mem::transmute::<*mut c_void, Sh2eRunFn>(sym("aot_sh2e_run")?) };

        Ok(Self {
            handle,
            init_fn_table,
            sh2e_run,
        })
    }
}

impl Drop for AotLibrary {
    fn drop(&mut self) {
        if !self.handle.is_null() {
            unsafe {
                #[cfg(unix)]
                libc::dlclose(self.handle);
                #[cfg(windows)]
                FreeLibrary(self.handle);
            }
        }
    }
}
