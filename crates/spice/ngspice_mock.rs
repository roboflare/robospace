//! Stand-in for libngspice. The unit tests dlopen this cdylib and drive every
//! callback the real binding installs. The mode file is per process so parallel
//! test binaries do not share a script.

use std::ffi::{CStr, CString};
use std::os::raw::{c_char, c_int, c_void};
use std::sync::Mutex;

type SendCharFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
type SendStatFn = unsafe extern "C" fn(*mut c_char, c_int, *mut c_void) -> c_int;
type ControlledExitFn = unsafe extern "C" fn(c_int, bool, bool, c_int, *mut c_void) -> c_int;
type SendDataFn = unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void) -> c_int;
type SendInitFn = unsafe extern "C" fn(*mut c_void, c_int, *mut c_void) -> c_int;
type BgThreadFn = unsafe extern "C" fn(bool, c_int, *mut c_void) -> c_int;
type GetVsrcFn = unsafe extern "C" fn(*mut f64, f64, *mut c_char, c_int, *mut c_void) -> c_int;

#[repr(C)]
pub struct VectorInfo {
    name: *mut c_char,
    v_type: c_int,
    v_flags: i16,
    _pad: i16,
    real: *mut f64,
    complex: *mut c_void,
    length: c_int,
}

struct Callbacks {
    send_char: Option<SendCharFn>,
    send_stat: Option<SendStatFn>,
    exit: Option<ControlledExitFn>,
    send_data: Option<SendDataFn>,
    send_init: Option<SendInitFn>,
    bg: Option<BgThreadFn>,
    get_vsrc: Option<GetVsrcFn>,
}

static CALLBACKS: Mutex<Callbacks> = Mutex::new(Callbacks {
    send_char: None,
    send_stat: None,
    exit: None,
    send_data: None,
    send_init: None,
    bg: None,
    get_vsrc: None,
});

fn mode() -> String {
    let path = format!("/tmp/robospace-ngspice-mode-{}", std::process::id());
    std::fs::read_to_string(path)
        .unwrap_or_else(|_| "ok".into())
        .trim()
        .to_string()
}

fn fire_callbacks() {
    let callbacks = CALLBACKS.lock().expect("callbacks");
    unsafe {
        if let Some(send) = callbacks.send_char {
            send(std::ptr::null_mut(), 0, std::ptr::null_mut());
            let ready = CString::new("spice-ready").unwrap();
            send(ready.as_ptr() as *mut c_char, 0, std::ptr::null_mut());
            let mut big = vec![b'a'; 9000];
            big.push(0);
            send(big.as_ptr() as *mut c_char, 0, std::ptr::null_mut());
            let bad = b"\xff\x00";
            send(bad.as_ptr() as *mut c_char, 0, std::ptr::null_mut());
        }
        if let Some(send) = callbacks.send_stat {
            let text = CString::new("stat").unwrap();
            send(text.as_ptr() as *mut c_char, 0, std::ptr::null_mut());
        }
        if let Some(exit) = callbacks.exit {
            exit(0, false, false, 0, std::ptr::null_mut());
        }
        if let Some(send) = callbacks.send_data {
            send(std::ptr::null_mut(), 0, 0, std::ptr::null_mut());
        }
        if let Some(send) = callbacks.send_init {
            send(std::ptr::null_mut(), 0, std::ptr::null_mut());
        }
        if let Some(bg) = callbacks.bg {
            bg(true, 0, std::ptr::null_mut());
        }
    }
}

fn sample_sources() {
    let get = CALLBACKS.lock().expect("callbacks").get_vsrc;
    let Some(get) = get else {
        return;
    };
    unsafe {
        let mut voltage = 0.0;
        get(
            std::ptr::null_mut(),
            0.0,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
        );
        get(
            &mut voltage,
            0.0,
            std::ptr::null_mut(),
            0,
            std::ptr::null_mut(),
        );
        let named = CString::new("Vcmd_Test").unwrap();
        get(
            &mut voltage,
            0.5,
            named.as_ptr() as *mut c_char,
            1,
            std::ptr::null_mut(),
        );
        let missing = CString::new("missing").unwrap();
        get(
            &mut voltage,
            0.5,
            missing.as_ptr() as *mut c_char,
            1,
            std::ptr::null_mut(),
        );
    }
}

#[no_mangle]
pub unsafe extern "C" fn ngSpice_Init(
    send_char: Option<SendCharFn>,
    send_stat: Option<SendStatFn>,
    exit: Option<ControlledExitFn>,
    send_data: Option<SendDataFn>,
    send_init: Option<SendInitFn>,
    bg: Option<BgThreadFn>,
    _user: *mut c_void,
) -> c_int {
    {
        let mut callbacks = CALLBACKS.lock().expect("callbacks");
        callbacks.send_char = send_char;
        callbacks.send_stat = send_stat;
        callbacks.exit = exit;
        callbacks.send_data = send_data;
        callbacks.send_init = send_init;
        callbacks.bg = bg;
    }
    if mode() == "init" {
        return 2;
    }
    fire_callbacks();
    0
}

#[no_mangle]
pub unsafe extern "C" fn ngSpice_Init_Sync(
    get_vsrc: Option<GetVsrcFn>,
    _a: *mut c_void,
    _b: *mut c_void,
    _ident: *mut c_int,
    _user: *mut c_void,
) -> c_int {
    CALLBACKS.lock().expect("callbacks").get_vsrc = get_vsrc;
    if mode() == "sync" {
        return 3;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn ngSpice_Command(line: *mut c_char) -> c_int {
    if line.is_null() {
        return 0;
    }
    let text = unsafe { CStr::from_ptr(line) }.to_string_lossy();
    if text == "op" {
        sample_sources();
        if mode() == "logfail" {
            let callbacks = CALLBACKS.lock().expect("callbacks");
            if let Some(send) = callbacks.send_char {
                let message = CString::new("Warning: singular matrix").unwrap();
                unsafe {
                    send(message.as_ptr() as *mut c_char, 0, std::ptr::null_mut());
                }
            }
        }
    }
    if mode() == "cmd" {
        return 4;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn ngSpice_Circ(_lines: *mut *mut c_char) -> c_int {
    if mode() == "circ" {
        return 5;
    }
    0
}

#[no_mangle]
pub unsafe extern "C" fn ngGet_Vec_Info(name: *mut c_char) -> *mut VectorInfo {
    let mode = mode();
    if mode == "vecnull" {
        return std::ptr::null_mut();
    }
    if mode == "vecsome" && !name.is_null() {
        let text = unsafe { CStr::from_ptr(name) }.to_string_lossy();
        if !text.contains("bat48") {
            return std::ptr::null_mut();
        }
    }
    if !name.is_null() {
        let text = unsafe { CStr::from_ptr(name) }.to_string_lossy();
        if text.chars().any(|ch| ch.is_ascii_uppercase()) {
            return std::ptr::null_mut();
        }
    }
    let real: &'static mut [f64] = Box::leak(vec![0.2_f64, 0.42].into_boxed_slice());
    let label = Box::leak(Box::new(CString::new("v(node)").unwrap()));
    let info = Box::leak(Box::new(VectorInfo {
        name: label.as_ptr() as *mut c_char,
        v_type: 3,
        v_flags: 0,
        _pad: 0,
        real: real.as_mut_ptr(),
        complex: std::ptr::null_mut(),
        length: 2,
    }));
    if mode == "vecnoreal" {
        info.real = std::ptr::null_mut();
        info.length = 1;
    } else if mode == "veclen0" {
        info.length = 0;
    }
    info
}
