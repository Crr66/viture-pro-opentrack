//! Runtime FFI bindings to Viture's closed-source `glasses.dll` (SDK v2.x).
//!
//! We load the DLL dynamically with `libloading` rather than linking the import
//! library at build time. This means:
//!   * No `.lib` needed, and `cargo build` works without the SDK present.
//!   * The DLL must be found next to the exe (or on `PATH`) at *runtime*.
//!
//! All signatures here are transcribed from the official headers in the VITURE
//! XR Glasses SDK for Windows (`include/*.h`), cross-checked against the actual
//! export table of `glasses.dll` (all symbols are undecorated C exports).

use std::ffi::c_void;
use std::os::raw::{c_char, c_int, c_void as c_void_t};
use std::sync::OnceLock;

use libloading::{Library, Symbol};

/// Result codes from `viture_result.h`. Functions return 0 on success, negative
/// on failure.
pub const SUCCESS: c_int = 0;
pub const ERROR_INVALID_PARAM: c_int = -1;
pub const ERROR_USB_UNAVAILABLE: c_int = -2;
pub const ERROR_USB_EXEC: c_int = -3;
pub const ERROR_NOT_SUPPORTED: c_int = -4;
pub const ERROR_NO_DATA: c_int = -5;
pub const ERROR_DATA_PARSE: c_int = -6;
pub const ERROR_DEVICE_REJECTED: c_int = -7;
pub const ERROR_CALIB_INIT: c_int = -8;
pub const ERROR_SERIAL_FETCH: c_int = -9;
pub const ERROR_INVALID_STATE: c_int = -10;
pub const ERROR_UNKNOWN: c_int = -99;

/// Map an error code to a human-readable string (for diagnostics only).
pub fn err_str(code: c_int) -> &'static str {
    match code {
        SUCCESS => "success",
        ERROR_INVALID_PARAM => "invalid parameter",
        ERROR_USB_UNAVAILABLE => "USB unavailable",
        ERROR_USB_EXEC => "USB I/O error",
        ERROR_NOT_SUPPORTED => "not supported by this device",
        ERROR_NO_DATA => "no data (timeout)",
        ERROR_DATA_PARSE => "data parse error",
        ERROR_DEVICE_REJECTED => "device rejected the command",
        ERROR_CALIB_INIT => "calibration init failed",
        ERROR_SERIAL_FETCH => "serial-number fetch failed",
        ERROR_INVALID_STATE => "invalid state",
        ERROR_UNKNOWN => "unknown error",
        _ => "unrecognized error code",
    }
}

// ---- Constants from viture_protocol_public.h --------------------------------

/// `VITURE_IMU_MODE_POSE` — stream processed pose (roll/pitch/yaw + quaternion).
/// The glasses fuse the IMU internally; we get orientation directly.
pub const IMU_MODE_POSE: u8 = 1;
// `VITURE_IMU_FREQUENCY_HIGH` — 500 Hz pose reports. Lower CPU than polling
// faster, and plenty of headroom over Opentrack's 250 Hz pose rate.
#[allow(dead_code)]
pub const IMU_FREQUENCY_LOW: u8 = 0; // 60 Hz
#[allow(dead_code)]
pub const IMU_FREQUENCY_MEDIUM_LOW: u8 = 1; // 90 Hz
#[allow(dead_code)]
pub const IMU_FREQUENCY_MEDIUM: u8 = 2; // 120 Hz
#[allow(dead_code)]
pub const IMU_FREQUENCY_MEDIUM_HIGH: u8 = 3; // 240 Hz
#[allow(dead_code)]
pub const IMU_FREQUENCY_HIGH: u8 = 4; // 500 Hz

/// `XRDeviceProviderHandle` — opaque pointer (typedef void* in the C header).
pub type Handle = *mut c_void;

/// Device-type enum (`XRDeviceType`). The Viture Pro reports as GEN2.
pub const DEVICE_TYPE_GEN1: c_int = 0;
pub const DEVICE_TYPE_GEN2: c_int = 1;
pub const DEVICE_TYPE_CARINA: c_int = 2;

// ---- Log levels (viture_macros_public.h) -----------------------------------
// Currently unused (the SDK's set_log_level/hook calls crash in our context —
// see main.rs note), but kept as part of the SDK API surface for when we route
// SDK diagnostics through a file-based log path instead of the in-process hook.

#[allow(dead_code)]
pub const LOG_LEVEL_NONE: c_int = 0;
#[allow(dead_code)]
pub const LOG_LEVEL_ERROR: c_int = 1;
#[allow(dead_code)]
pub const LOG_LEVEL_INFO: c_int = 2;
#[allow(dead_code)]
pub const LOG_LEVEL_DEBUG: c_int = 3;

// ---- Callback function pointer types ----------------------------------------

/// `LogHook`: `void (*)(int level, const char* tag, const char* message)`.
/// Called by the SDK for every log line. We forward these to our stderr so SDK
/// diagnostics appear alongside our own — essential when the SDK rejects a
/// device or silently exits.
pub type LogHook = unsafe extern "C" fn(level: c_int, tag: *const c_char, message: *const c_char);

/// `GlassStateCallback`: `void (*)(int glass_state_id, int glass_value)`.
/// We don't use it for pose data, but must pass *something* (or nothing) when
/// the demo registers it. We register a no-op.
pub type GlassStateCallback = unsafe extern "C" fn(glass_state_id: c_int, glass_value: c_int);

/// `VitureImuPoseCallback`: `void (*)(float* data, uint64_t timestamp)`.
///
/// `data` points to 7 floats in NWU (North-West-Up) frame:
///   `[0]=roll, [1]=pitch, [2]=yaw, [3]=q_w, [4]=q_x, [5]=q_y, [6]=q_z`
/// with Euler angles in **degrees** and a unit quaternion. This callback runs
/// on the SDK's internal IMU thread.
pub type ImuPoseCallback = unsafe extern "C" fn(data: *const f32, timestamp: u64);

/// The loaded SDK library plus resolved function pointers.
pub struct Sdk {
    _lib: Library, // kept alive to hold the DLL
    pub create: unsafe extern "C" fn(product_id: c_int) -> Handle,
    pub initialize: unsafe extern "C" fn(
        handle: Handle,
        custom_config: *const c_char,
        cache_file_dir: *const c_char,
    ) -> c_int,
    pub start: unsafe extern "C" fn(handle: Handle) -> c_int,
    pub stop: unsafe extern "C" fn(handle: Handle) -> c_int,
    pub shutdown: unsafe extern "C" fn(handle: Handle) -> c_int,
    pub destroy: unsafe extern "C" fn(handle: Handle),
    pub register_state_callback:
        unsafe extern "C" fn(handle: Handle, callback: GlassStateCallback) -> c_int,
    pub register_imu_pose_callback:
        unsafe extern "C" fn(handle: Handle, callback: ImuPoseCallback) -> c_int,
    pub open_imu:
        unsafe extern "C" fn(handle: Handle, imu_mode: u8, imu_report_frequency: u8) -> c_int,
    pub close_imu: unsafe extern "C" fn(handle: Handle, imu_mode: u8) -> c_int,
    pub is_product_id_valid: unsafe extern "C" fn(product_id: c_int) -> c_int,
    pub get_device_type: unsafe extern "C" fn(handle: Handle) -> c_int,
    pub get_market_name: unsafe extern "C" fn(
        product_id: c_int,
        market_name: *mut c_char,
        length: *mut c_int,
    ) -> c_int,
    #[allow(dead_code)]
    pub set_log_level: unsafe extern "C" fn(level: c_int),
    #[allow(dead_code)]
    pub set_log_hook: unsafe extern "C" fn(hook: Option<LogHook>),
}

impl Sdk {
    /// Load `glasses.dll`. Searches the directory of the running executable
    /// first (the recommended deploy layout), then the default DLL search order.
    pub fn load() -> Result<Self, String> {
        // Add the exe's own directory to the front of the search path so that
        // dropping glasses.dll next to the binary Just Works, regardless of the
        // current working directory.
        if let Some(exe_dir) = std::env::current_exe()
            .ok()
            .and_then(|p| p.parent().map(|p| p.as_os_str().to_owned()))
        {
            // Safety: SetDllDirectoryW adds a directory to the search path; the
            // string is a valid wide-char path we own for the duration of the call.
            unsafe {
                use std::os::windows::ffi::OsStrExt;
                let mut wide: Vec<u16> = exe_dir.encode_wide().collect();
                wide.push(0);
                extern "system" {
                    fn SetDllDirectoryW(lp: *const u16) -> i32;
                }
                SetDllDirectoryW(wide.as_ptr());
            }
        }

        let lib = unsafe {
            Library::new("glasses.dll")
                .or_else(|_| Library::new("viture_sdk\\glasses.dll"))
                .map_err(|e| {
                    format!(
                        "glasses.dll could not be loaded. ALL of the SDK's runtime \
                         DLLs must sit next to the executable: glasses.dll, \
                         libusb-1.0.dll, opencv_world4100.dll, glew32.dll, and \
                         carina_vio.dll. glasses.dll links the others and fails to \
                         load if any are missing. Underlying error: {e}"
                    )
                })?
        };

        unsafe {
            macro_rules! sym {
                ($name:literal) => {{
                    let s: Symbol<unsafe extern "C" fn()> = lib
                        .get($name.as_bytes())
                        .map_err(|e| format!("missing export {}: {e}", $name))?;
                    std::mem::transmute_copy(&s)
                }};
            }

            // transmute_copy lets us pull the function pointer out while moving
            // ownership of the Library into the struct; Symbol borrows are dropped.
            Ok(Sdk {
                create: sym!("xr_device_provider_create"),
                initialize: sym!("xr_device_provider_initialize"),
                start: sym!("xr_device_provider_start"),
                stop: sym!("xr_device_provider_stop"),
                shutdown: sym!("xr_device_provider_shutdown"),
                destroy: sym!("xr_device_provider_destroy"),
                register_state_callback: sym!("xr_device_provider_register_state_callback"),
                register_imu_pose_callback: sym!("xr_device_provider_register_imu_pose_callback"),
                open_imu: sym!("xr_device_provider_open_imu"),
                close_imu: sym!("xr_device_provider_close_imu"),
                is_product_id_valid: sym!("xr_device_provider_is_product_id_valid"),
                get_device_type: sym!("xr_device_provider_get_device_type"),
                get_market_name: sym!("xr_device_provider_get_market_name"),
                set_log_level: sym!("xr_device_provider_set_log_level"),
                set_log_hook: sym!("xr_device_provider_set_log_hook"),
                _lib: lib,
            })
        }
    }

    /// Friendly label for a device-type enum value.
    pub fn device_type_label(t: c_int) -> &'static str {
        match t {
            DEVICE_TYPE_GEN1 => "Gen1",
            DEVICE_TYPE_GEN2 => "Gen2",
            DEVICE_TYPE_CARINA => "Carina",
            _ => "Unknown",
        }
    }
}

// A single cached library instance. The DLL is process-wide state internally,
// so loading it more than once is not meaningful.
static SDK: OnceLock<Sdk> = OnceLock::new();

/// Get the process-wide SDK instance, loading it on first use.
pub fn sdk() -> Result<&'static Sdk, String> {
    // `OnceLock::get_or_try_init` is unstable, so use the manual pattern.
    if let Some(s) = SDK.get() {
        return Ok(s);
    }
    match Sdk::load() {
        Ok(s) => {
            // get_or_init: another thread may have raced; either way we end up
            // with the same single instance. The Sdk we just built is dropped if
            // it lost the race, which is fine (it only holds a Library handle).
            Ok(SDK.get_or_init(|| s))
        }
        Err(e) => Err(e),
    }
}

// Re-export the c_void alias used elsewhere if needed.
#[allow(dead_code)]
type CVoid = c_void_t;
