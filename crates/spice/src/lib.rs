//! Runtime binding to the system `libngspice` shared library.
//!
//! The library is process-global. One deck can be loaded, then solved again
//! as external source values change. A crash inside ngspice takes the process
//! with it; callers keep decks small and averaged.

use std::collections::HashMap;
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::path::PathBuf;
use std::sync::{Mutex, OnceLock};

use libloading::Library;

#[derive(Debug, thiserror::Error)]
pub enum SpiceError {
    #[error("libngspice is not installed ({0})")]
    Missing(String),
    #[error("ngspice: {0}")]
    Engine(String),
}

pub type Result<T> = std::result::Result<T, SpiceError>;

const CANDIDATES: &[&str] = &[
    "libngspice.so.0",
    "libngspice.so",
    "/usr/lib/x86_64-linux-gnu/libngspice.so.0",
    "/usr/lib/x86_64-linux-gnu/libngspice.so",
    "/usr/lib/aarch64-linux-gnu/libngspice.so.0",
    "/lib/x86_64-linux-gnu/libngspice.so.0",
];

pub fn library_path() -> Option<PathBuf> {
    for candidate in CANDIDATES {
        if unsafe { Library::new(candidate) }.is_ok() {
            return Some(PathBuf::from(candidate));
        }
    }
    None
}

pub fn available() -> bool {
    library_path().is_some()
}

#[repr(C)]
struct VectorInfo {
    name: *mut c_char,
    v_type: c_int,
    v_flags: i16,
    _pad: i16,
    real: *mut f64,
    complex: *mut c_void,
    length: c_int,
}

type SendCharFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
type SendStatFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
type ControlledExitFn = unsafe extern "C" fn(c_int, bool, bool, c_int, *mut c_void) -> c_int;
type SendDataFn = unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void) -> c_int;
type SendInitDataFn = unsafe extern "C" fn(*mut c_void, c_int, *mut c_void) -> c_int;
type BgThreadFn = unsafe extern "C" fn(bool, c_int, *mut c_void) -> c_int;
type GetVsrcFn = unsafe extern "C" fn(*mut f64, f64, *mut c_char, c_int, *mut c_void) -> c_int;
type InitFn = unsafe extern "C" fn(
    Option<SendCharFn>,
    Option<SendStatFn>,
    Option<ControlledExitFn>,
    Option<SendDataFn>,
    Option<SendInitDataFn>,
    Option<BgThreadFn>,
    *mut c_void,
) -> c_int;
type InitSyncFn = unsafe extern "C" fn(
    Option<GetVsrcFn>,
    *mut c_void,
    *mut c_void,
    *mut c_int,
    *mut c_void,
) -> c_int;
type CommandFn = unsafe extern "C" fn(*mut c_char) -> c_int;
type CircFn = unsafe extern "C" fn(*mut *mut c_char) -> c_int;
type VecInfoFn = unsafe extern "C" fn(*mut c_char) -> *mut VectorInfo;

struct Api {
    command: CommandFn,
    circ: CircFn,
    vec_info: VecInfoFn,
}

struct Loaded {
    deck: String,
    api: Api,
}

fn state() -> &'static Mutex<Option<Loaded>> {
    static STATE: OnceLock<Mutex<Option<Loaded>>> = OnceLock::new();
    STATE.get_or_init(|| Mutex::new(None))
}

fn external() -> &'static Mutex<HashMap<String, f64>> {
    static EXTERNAL: OnceLock<Mutex<HashMap<String, f64>>> = OnceLock::new();
    EXTERNAL.get_or_init(|| Mutex::new(HashMap::new()))
}

fn log_buf() -> &'static Mutex<String> {
    static LOG: OnceLock<Mutex<String>> = OnceLock::new();
    LOG.get_or_init(|| Mutex::new(String::new()))
}

unsafe extern "C" fn send_char(message: *mut c_char, _id: c_int, _user: *mut c_void) -> c_int {
    if message.is_null() {
        return 0;
    }
    if let Ok(text) = unsafe { CStr::from_ptr(message) }.to_str() {
        let mut log = log_buf().lock().expect("spice log");
        log.push_str(text);
        log.push('\n');
        if log.len() > 8000 {
            let drain = log.len() - 4000;
            log.drain(..drain);
        }
    }
    0
}

unsafe extern "C" fn send_stat(_message: *mut c_char, _id: c_int, _user: *mut c_void) -> c_int {
    0
}

unsafe extern "C" fn controlled_exit(
    _status: c_int,
    _immediate: bool,
    _quit: bool,
    _id: c_int,
    _user: *mut c_void,
) -> c_int {
    0
}

unsafe extern "C" fn send_data(
    _data: *mut c_void,
    _count: c_int,
    _id: c_int,
    _user: *mut c_void,
) -> c_int {
    0
}

unsafe extern "C" fn send_init(_data: *mut c_void, _id: c_int, _user: *mut c_void) -> c_int {
    0
}

unsafe extern "C" fn bg_thread(_running: bool, _id: c_int, _user: *mut c_void) -> c_int {
    0
}

unsafe extern "C" fn get_vsrc(
    voltage: *mut f64,
    _time: f64,
    name: *mut c_char,
    _id: c_int,
    _user: *mut c_void,
) -> c_int {
    if voltage.is_null() {
        return 0;
    }
    let key = if name.is_null() {
        String::new()
    } else {
        unsafe { CStr::from_ptr(name) }
            .to_string_lossy()
            .trim()
            .to_ascii_lowercase()
    };
    let value = external()
        .lock()
        .expect("spice sources")
        .get(&key)
        .copied()
        .unwrap_or(0.0);
    unsafe { *voltage = value };
    0
}

fn load_api() -> Result<Api> {
    let path = library_path().ok_or_else(|| {
        SpiceError::Missing(
            "install libngspice0 (the shared library ngspice exports as libngspice.so.0)".into(),
        )
    })?;
    let library = unsafe { Library::new(&path) }
        .map_err(|error| SpiceError::Missing(format!("{}: {error}", path.display())))?;
    let library = Box::leak(Box::new(library));
    unsafe {
        let init: libloading::Symbol<InitFn> = library
            .get(b"ngSpice_Init\0")
            .map_err(|error| SpiceError::Engine(format!("ngSpice_Init: {error}")))?;
        let init_sync: libloading::Symbol<InitSyncFn> = library
            .get(b"ngSpice_Init_Sync\0")
            .map_err(|error| SpiceError::Engine(format!("ngSpice_Init_Sync: {error}")))?;
        let command: libloading::Symbol<CommandFn> = library
            .get(b"ngSpice_Command\0")
            .map_err(|error| SpiceError::Engine(format!("ngSpice_Command: {error}")))?;
        let circ: libloading::Symbol<CircFn> = library
            .get(b"ngSpice_Circ\0")
            .map_err(|error| SpiceError::Engine(format!("ngSpice_Circ: {error}")))?;
        let vec_info: libloading::Symbol<VecInfoFn> = library
            .get(b"ngGet_Vec_Info\0")
            .map_err(|error| SpiceError::Engine(format!("ngGet_Vec_Info: {error}")))?;
        let status = init(
            Some(send_char),
            Some(send_stat),
            Some(controlled_exit),
            Some(send_data),
            Some(send_init),
            Some(bg_thread),
            std::ptr::null_mut(),
        );
        if status != 0 {
            return Err(SpiceError::Engine(format!(
                "ngSpice_Init returned {status}"
            )));
        }
        let mut ident: c_int = 1;
        let status = init_sync(
            Some(get_vsrc),
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            &mut ident,
            std::ptr::null_mut(),
        );
        if status != 0 {
            return Err(SpiceError::Engine(format!(
                "ngSpice_Init_Sync returned {status}"
            )));
        }
        Ok(Api {
            command: *command,
            circ: *circ,
            vec_info: *vec_info,
        })
    }
}

fn command(api: &Api, line: &str) -> Result<()> {
    let owned = CString::new(line)
        .map_err(|_| SpiceError::Engine(format!("interior nul in command `{line}`")))?;
    let status = unsafe { (api.command)(owned.as_ptr() as *mut c_char) };
    if status != 0 {
        let log = log_buf().lock().expect("spice log").clone();
        return Err(SpiceError::Engine(format!(
            "command `{line}` returned {status}\n{log}"
        )));
    }
    Ok(())
}

fn load_deck(api: &Api, lines: &[String]) -> Result<()> {
    let mut owned = Vec::with_capacity(lines.len());
    for line in lines {
        owned.push(
            CString::new(line.as_str())
                .map_err(|_| SpiceError::Engine(format!("interior nul in deck line `{line}`")))?,
        );
    }
    let mut ptrs: Vec<*mut c_char> = owned
        .iter_mut()
        .map(|line| line.as_ptr() as *mut c_char)
        .collect();
    ptrs.push(std::ptr::null_mut());
    let status = unsafe { (api.circ)(ptrs.as_mut_ptr()) };
    // ngspice copies the lines during the call. Keep `owned` alive until it returns.
    drop(owned);
    if status != 0 {
        let log = log_buf().lock().expect("spice log").clone();
        return Err(SpiceError::Engine(format!(
            "ngSpice_Circ returned {status}\n{log}"
        )));
    }
    Ok(())
}

fn read_probe(api: &Api, probe: &str) -> Option<f64> {
    let name = CString::new(probe).ok()?;
    let info = unsafe { (api.vec_info)(name.as_ptr() as *mut c_char) };
    if info.is_null() {
        return None;
    }
    let info = unsafe { &*info };
    if info.real.is_null() || info.length <= 0 {
        return None;
    }
    Some(unsafe { *info.real.add((info.length as usize) - 1) })
}

/// Solve one operating point.
///
/// `lines` is a complete deck (title first, `.end` last). `external` maps
/// lower-case source names (`vcmd_hip`) to volts. `probes` are ngspice vector
/// names such as `v(vin)` or `i(vsense_typec)`.
pub fn operating_point(
    lines: &[String],
    external_sources: &HashMap<String, f64>,
    probes: &[String],
) -> Result<HashMap<String, f64>> {
    let deck = lines.join("\n");
    {
        let mut sources = external().lock().expect("spice sources");
        sources.clear();
        for (name, value) in external_sources {
            sources.insert(name.to_ascii_lowercase(), *value);
        }
    }

    let mut guard = state().lock().expect("spice session");
    if guard.is_none() {
        *guard = Some(Loaded {
            deck: String::new(),
            api: load_api()?,
        });
    }
    let loaded = guard.as_mut().expect("spice just loaded");
    if loaded.deck != deck {
        if !loaded.deck.is_empty() {
            // One shared library, one circuit. Drop the previous analysis
            // before loading another netlist in this process.
            let _ = command(&loaded.api, "destroy all");
        }
        load_deck(&loaded.api, lines)?;
        loaded.deck = deck;
    }
    log_buf().lock().expect("spice log").clear();
    command(&loaded.api, "op")?;

    let mut values = HashMap::new();
    for probe in probes {
        if let Some(value) = read_probe(&loaded.api, probe)
            .or_else(|| read_probe(&loaded.api, &probe.to_ascii_lowercase()))
        {
            values.insert(probe.clone(), value);
        }
    }
    Ok(values)
}
