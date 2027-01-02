//! Tiny dependency-free leveled logging.
//!
//! Four levels, controlled by the global `--log` flag at runtime:
//!
//! | level    | shows                          | use                                  |
//! |----------|--------------------------------|--------------------------------------|
//! | `none`   | nothing                        | silent operation                     |
//! | `error`  | `error!` only                  | minimal: just failures               |
//! | `verbose`| `error!` + `verbose!` (default)| startup, lifecycle, recenter, drops  |
//! | `debug`  | everything                     | per-sample pose, IMU readings, timing|
//!
//! All output goes to **stderr** (so it never interferes with a shell pipeline),
//! each line prefixed with `[LEVEL]` for easy filtering (`2>&1 | grep`).
//!
//! The whole module is ~self-contained: set the level once with [`set_level`]
//! (usually from a parsed CLI flag), then use the [`error!`], [`verbose!`], and
//! [`debug!`] macros throughout the codebase.

use std::sync::atomic::{AtomicU8, Ordering};

/// Log severity. Ordering matters: higher = more verbose. `None` is 0.
///
/// Stored as `u8` in an atomic so the macros can check the threshold lock-free
/// from the hot path (the UDP send loop, the SDK IMU callback thread).
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Debug)]
#[repr(u8)]
pub enum Level {
    /// Suppress all output.
    None = 0,
    /// Errors only — failures that prevent operation.
    Error = 1,
    /// Errors plus normal lifecycle events: connect, disconnect, recenter,
    /// config. The default level.
    Verbose = 2,
    /// Everything, including per-sample pose values and IMU readings.
    Debug = 3,
}

impl Level {
    /// Parse a level from its CLI string form. Case-insensitive.
    pub fn parse(s: &str) -> Result<Self, String> {
        match s.to_ascii_lowercase().as_str() {
            "none" => Ok(Level::None),
            "error" => Ok(Level::Error),
            "verbose" => Ok(Level::Verbose),
            "debug" => Ok(Level::Debug),
            _ => Err(format!(
                "unknown log level '{s}' (expected: none | error | verbose | debug)"
            )),
        }
    }
}

impl std::fmt::Display for Level {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Level::None => "none",
            Level::Error => "error",
            Level::Verbose => "verbose",
            Level::Debug => "debug",
        })
    }
}

// The active threshold. Default Verbose so behaviour is unchanged if the flag
// is absent; `main()` overwrites it from the parsed `--log` argument.
static LEVEL: AtomicU8 = AtomicU8::new(Level::Verbose as u8);

/// Set the global log level. Call once at startup from the parsed CLI flag.
pub fn set_level(level: Level) {
    LEVEL.store(level as u8, Ordering::Relaxed);
}

/// Current level (for the rare place that needs to branch rather than use a macro).
/// Kept public even though unused now — handy when extending logging later.
#[allow(dead_code)]
pub fn level() -> Level {
    // Safety: the only values ever stored are valid Level discriminants.
    match LEVEL.load(Ordering::Relaxed) {
        0 => Level::None,
        1 => Level::Error,
        2 => Level::Verbose,
        _ => Level::Debug,
    }
}

#[inline]
pub fn enabled(level: Level) -> bool {
    LEVEL.load(Ordering::Relaxed) >= level as u8
}

/// Emit a line at the given level if enabled. The `tag` is the short prefix
/// shown after the bracket (`error`/`verb`/`dbg`) — kept distinct from the
/// public level name so `debug` (the level) vs `dbg` (the tag) can't collide
/// in grep output.
///
/// `pub` because the `#[macro_export]` macros expand at the call site and
/// reference this via `$crate::log::emit`, so it must be reachable from any
/// module in the crate.
#[repr(C)]
struct SystemTime {
    year: u16,
    month: u16,
    day_of_week: u16,
    day: u16,
    hour: u16,
    minute: u16,
    second: u16,
    milliseconds: u16,
}

unsafe extern "system" {
    fn GetLocalTime(lp_system_time: *mut SystemTime);
}

fn timestamp() -> String {
    let mut st = SystemTime {
        year: 0,
        month: 0,
        day_of_week: 0,
        day: 0,
        hour: 0,
        minute: 0,
        second: 0,
        milliseconds: 0,
    };
    unsafe { GetLocalTime(&mut st) };
    format!(
        "{:02}:{:02}:{:02}.{:03}",
        st.hour, st.minute, st.second, st.milliseconds
    )
}

pub fn emit(level_tag: &str, msg: std::fmt::Arguments<'_>) {
    eprintln!("[{}] [{level_tag}] {msg}", timestamp());
}

/// Log at `Error` level. Always shown unless `--log none`.
#[macro_export]
macro_rules! error {
    ($($arg:tt)*) => {
        if $crate::log::enabled($crate::log::Level::Error) {
            $crate::log::emit("error", format_args!($($arg)*));
        }
    };
}

/// Log at `Verbose` level (the default). Shown at `verbose` and `debug`.
#[macro_export]
macro_rules! verbose {
    ($($arg:tt)*) => {
        if $crate::log::enabled($crate::log::Level::Verbose) {
            $crate::log::emit("verb", format_args!($($arg)*));
        }
    };
}

/// Log at `Debug` level. Shown only at `debug`. Use for per-sample data.
#[macro_export]
macro_rules! debug {
    ($($arg:tt)*) => {
        if $crate::log::enabled($crate::log::Level::Debug) {
            $crate::log::emit("dbg", format_args!($($arg)*));
        }
    };
}
