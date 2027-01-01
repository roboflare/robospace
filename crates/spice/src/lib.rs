//! Runtime binding to the system `libngspice` shared library.
//!
//! The library is process-global. One deck can be loaded, then solved again
//! as external source values change. A crash inside ngspice takes the process
//! with it; callers keep decks small and averaged.

use std::cell::RefCell;
use std::collections::HashMap;
use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::path::{Path, PathBuf};
use std::sync::{Mutex, MutexGuard, OnceLock};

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

thread_local! {
    static LIBRARY_OVERRIDE: RefCell<Option<PathBuf>> = const { RefCell::new(None) };
}

static TEST_LOCK: Mutex<()> = Mutex::new(());

/// Process-wide lock for tests that swap the ngspice library.
pub fn test_guard() -> MutexGuard<'static, ()> {
    TEST_LOCK
        .lock()
        .unwrap_or_else(|poison| poison.into_inner())
}

/// `Some` empty path forces the library to look missing. `None` searches the system.
pub fn set_library_override(path: Option<PathBuf>) {
    LIBRARY_OVERRIDE.with(|slot| *slot.borrow_mut() = path);
}

pub fn library_path() -> Option<PathBuf> {
    let mut candidates = Vec::new();
    let forced = LIBRARY_OVERRIDE.with(|slot| slot.borrow().clone());
    if let Some(path) = forced {
        if path.as_os_str().is_empty() {
            return None;
        }
        candidates.push(path);
    }
    for candidate in CANDIDATES {
        candidates.push(PathBuf::from(candidate));
    }
    candidates
        .into_iter()
        .find(|candidate| unsafe { Library::new(candidate) }.is_ok())
}

/// Compile the in-tree ngspice stand-in once per process.
pub fn compile_mock_library() -> std::io::Result<PathBuf> {
    let source = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("ngspice_mock.rs");
    let out_dir = std::env::temp_dir().join(format!("robospace-ngspice-{}", std::process::id()));
    std::fs::create_dir_all(&out_dir)?;
    let output = out_dir.join("libngspice.so");
    if output.is_file() {
        return Ok(output);
    }
    let status = std::process::Command::new("rustc")
        .args([
            "--edition=2021",
            "--crate-type=cdylib",
            "--crate-name=ngspice_mock",
        ])
        .arg(&source)
        .arg("-o")
        .arg(&output)
        .status()?;
    finish_compile(status, output)
}

fn finish_compile(status: std::process::ExitStatus, output: PathBuf) -> std::io::Result<PathBuf> {
    if status.success() {
        Ok(output)
    } else {
        Err(std::io::Error::other(format!("rustc exited with {status}")))
    }
}

pub fn mock_mode_path() -> PathBuf {
    PathBuf::from(format!(
        "/tmp/robospace-ngspice-mode-{}",
        std::process::id()
    ))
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

#[derive(Clone, Copy, Debug)]
struct Api {
    command: CommandFn,
    circ: CircFn,
    vec_info: VecInfoFn,
}

struct Loaded {
    path: PathBuf,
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

fn open_shared(path: &Path) -> Result<Library> {
    unsafe { Library::new(path) }
        .map_err(|error| SpiceError::Missing(format!("{}: {error}", path.display())))
}

fn load_api() -> Result<(PathBuf, Api)> {
    let path = library_path().ok_or_else(|| {
        SpiceError::Missing(
            "install libngspice0 (the shared library ngspice exports as libngspice.so.0)".into(),
        )
    })?;
    let library = Box::leak(Box::new(open_shared(&path)?));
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
        Ok((
            path,
            Api {
                command: *command,
                circ: *circ,
                vec_info: *vec_info,
            },
        ))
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
    let wanted = library_path();
    let reload = match (guard.as_ref(), wanted.as_ref()) {
        (Some(loaded), Some(path)) => loaded.path != *path,
        (None, Some(_)) => true,
        (_, None) => {
            return Err(SpiceError::Missing(
                "install libngspice0 (the shared library ngspice exports as libngspice.so.0)"
                    .into(),
            ));
        }
    };
    if reload {
        let (path, api) = load_api()?;
        *guard = Some(Loaded {
            path,
            deck: String::new(),
            api,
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
    let log = log_buf().lock().expect("spice log").clone();
    if log_reports_failure(&log) {
        return Err(SpiceError::Engine(format!("operating point failed\n{log}")));
    }

    let mut values = HashMap::new();
    for probe in probes {
        if let Some(value) = read_probe(&loaded.api, probe)
            .or_else(|| read_probe(&loaded.api, &probe.to_ascii_lowercase()))
        {
            values.insert(probe.clone(), value);
        }
    }
    if !probes.is_empty() && values.is_empty() {
        return Err(SpiceError::Engine(
            "operating point produced no vectors (circuit not parsed or singular matrix)".into(),
        ));
    }
    Ok(values)
}

fn log_reports_failure(log: &str) -> bool {
    let lower = log.to_ascii_lowercase();
    lower.contains("circuit not parsed")
        || lower.contains("singular matrix")
        || lower.contains("error:")
        || lower.contains("fatal")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;

    struct Reset;
    impl Drop for Reset {
        fn drop(&mut self) {
            set_library_override(None);
            let _ = std::fs::remove_file(mock_mode_path());
        }
    }

    fn set_mode(mode: &str) {
        let mut file = std::fs::File::create(mock_mode_path()).unwrap();
        writeln!(file, "{mode}").unwrap();
    }

    fn compile_source(name: &str, source: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("robospace-ng-{name}-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let src = dir.join(format!("{name}.rs"));
        let output = dir.join(format!("lib{name}.so"));
        if !output.is_file() {
            std::fs::write(&src, source).unwrap();
            let status = std::process::Command::new("rustc")
                .args(["--edition=2021", "--crate-type=cdylib", "--crate-name"])
                .arg(name)
                .arg(&src)
                .arg("-o")
                .arg(&output)
                .status()
                .unwrap();
            assert!(status.success(), "{name} failed to compile");
        }
        output
    }

    fn partial(name: &str, body: &str) -> PathBuf {
        let source = format!(
            r#"
            use std::os::raw::{{c_char, c_int, c_void}};
            type SendCharFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
            type SendStatFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
            type ControlledExitFn = unsafe extern "C" fn(c_int, bool, bool, c_int, *mut c_void) -> c_int;
            type SendDataFn = unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void) -> c_int;
            type SendInitFn = unsafe extern "C" fn(*mut c_void, c_int, *mut c_void) -> c_int;
            type BgThreadFn = unsafe extern "C" fn(bool, c_int, *mut c_void) -> c_int;
            type GetVsrcFn = unsafe extern "C" fn(*mut f64, f64, *mut c_char, c_int, *mut c_void) -> c_int;
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Init(_: Option<SendCharFn>, _: Option<SendStatFn>, _: Option<ControlledExitFn>, _: Option<SendDataFn>, _: Option<SendInitFn>, _: Option<BgThreadFn>, _: *mut c_void) -> c_int {{ 0 }}
            {body}
            "#
        );
        compile_source(name, &source)
    }

    fn deck(title: &str) -> Vec<String> {
        vec![title.into(), "V1 n1 0 DC 1".into(), ".end".into()]
    }

    #[test]
    fn binding_covers_missing_library_failures_and_a_solve() {
        let _ = std::thread::spawn(|| {
            let _guard = TEST_LOCK.lock().unwrap();
            panic!("poison the spice test lock");
        })
        .join();
        let _guard = test_guard();
        let _reset = Reset;
        // A host with libngspice0 still has to report the library as missing
        // when the override is the empty path. A bad override falls through to
        // the system candidates, which may succeed.
        let _ = library_path();
        set_library_override(Some(PathBuf::new()));
        assert!(library_path().is_none());
        assert!(!available());
        let missing = load_api().unwrap_err();
        assert!(missing.to_string().contains("libngspice"));

        let text = std::env::temp_dir().join(format!("robospace-not-a-lib-{}", std::process::id()));
        std::fs::write(&text, b"not a shared library").unwrap();
        set_library_override(Some(text.clone()));
        let opened = open_shared(&text).unwrap_err();
        assert!(
            opened.to_string().contains(&text.display().to_string()),
            "{opened}"
        );

        set_library_override(Some(PathBuf::from("/no/such/libngspice.so")));
        let _ = library_path();

        let failed = std::process::Command::new("false").status().unwrap();
        assert!(finish_compile(failed, PathBuf::from("missing.so")).is_err());
        let empty = compile_source("empty_lib", "pub fn unused() {}");
        set_library_override(Some(empty));
        assert!(load_api().unwrap_err().to_string().contains("ngSpice_Init"));
        let again = compile_source("empty_lib", "pub fn unused() {}");
        assert!(again.is_file());

        let init_only = partial("init_only", "");
        set_library_override(Some(init_only));
        let error = load_api().unwrap_err();
        assert!(error.to_string().contains("ngSpice_Init_Sync"));

        let sync = r#"
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Init_Sync(_: Option<GetVsrcFn>, _: *mut c_void, _: *mut c_void, _: *mut c_int, _: *mut c_void) -> c_int { 0 }
        "#;
        set_library_override(Some(partial("init_sync", sync)));
        assert!(load_api()
            .unwrap_err()
            .to_string()
            .contains("ngSpice_Command"));

        let command_src = r#"
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Init_Sync(_: Option<GetVsrcFn>, _: *mut c_void, _: *mut c_void, _: *mut c_int, _: *mut c_void) -> c_int { 0 }
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Command(_: *mut c_char) -> c_int { 0 }
        "#;
        set_library_override(Some(partial("init_cmd", command_src)));
        assert!(load_api().unwrap_err().to_string().contains("ngSpice_Circ"));

        let circ = r#"
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Init_Sync(_: Option<GetVsrcFn>, _: *mut c_void, _: *mut c_void, _: *mut c_int, _: *mut c_void) -> c_int { 0 }
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Command(_: *mut c_char) -> c_int { 0 }
            #[no_mangle] pub unsafe extern "C" fn ngSpice_Circ(_: *mut *mut c_char) -> c_int { 0 }
        "#;
        set_library_override(Some(partial("init_circ", circ)));
        assert!(load_api()
            .unwrap_err()
            .to_string()
            .contains("ngGet_Vec_Info"));

        let mock = compile_mock_library().unwrap();
        let again = compile_mock_library().unwrap();
        assert_eq!(mock, again);
        set_library_override(Some(mock));
        assert!(available());
        set_mode("init");
        assert!(load_api()
            .unwrap_err()
            .to_string()
            .contains("ngSpice_Init returned"));
        set_mode("sync");
        assert!(load_api()
            .unwrap_err()
            .to_string()
            .contains("ngSpice_Init_Sync returned"));

        set_mode("ok");
        let mut external = HashMap::from([("Vcmd_Test".into(), 1.5)]);
        let values = operating_point(&deck("first"), &external, &["v(node)".into()]).unwrap();
        assert!((values["v(node)"] - 0.42).abs() < 1e-9);
        let again = operating_point(&deck("first"), &external, &["v(node)".into()]).unwrap();
        assert_eq!(again["v(node)"], values["v(node)"]);

        let upper = operating_point(&deck("first"), &external, &["V(node)".into()]).unwrap();
        assert!(upper["V(node)"].is_finite());

        set_mode("vecnull");
        let empty = operating_point(&deck("first"), &external, &["v(node)".into()]).unwrap_err();
        assert!(empty.to_string().contains("no vectors"), "{empty}");
        set_mode("vecnoreal");
        assert!(operating_point(&deck("first"), &external, &["v(node)".into()]).is_err());
        set_mode("veclen0");
        assert!(operating_point(&deck("first"), &external, &["v(node)".into()]).is_err());
        set_mode("logfail");
        let logged = operating_point(&deck("first"), &external, &["v(node)".into()]).unwrap_err();
        assert!(
            logged.to_string().contains("operating point failed"),
            "{logged}"
        );
        set_mode("ok");
        let none = operating_point(&deck("first"), &external, &[]).unwrap();
        assert!(none.is_empty());
        assert!(log_reports_failure("Warning: singular matrix"));
        assert!(log_reports_failure("circuit not parsed."));
        assert!(log_reports_failure("Error: no circuit"));
        assert!(log_reports_failure("Fatal error"));
        assert!(!log_reports_failure("spice-ready"));

        set_mode("circ");
        let error = operating_point(&deck("second"), &external, &["v(node)".into()]).unwrap_err();
        assert!(error.to_string().contains("ngSpice_Circ"));

        set_mode("cmd");
        external.insert("other".into(), 0.0);
        let error = operating_point(&deck("third"), &external, &["v(node)".into()]).unwrap_err();
        assert!(error.to_string().contains("returned"));

        set_mode("ok");
        let (_, api) = load_api().unwrap();
        assert!(command(&api, "a\0b").is_err());
        assert!(load_deck(&api, &["fine".into(), "a\0b".into()]).is_err());
        assert!(read_probe(&api, "a\0b").is_none());
        let _ = command(&api, "op");

        set_library_override(Some(PathBuf::new()));
        let missing =
            operating_point(&deck("gone"), &HashMap::new(), &["v(node)".into()]).unwrap_err();
        assert!(missing.to_string().contains("libngspice"));
    }
}
