//! viture-pro-opentrack: feeds 3DOF head orientation from Viture Pro XR glasses
//! into Opentrack over UDP.
//!
//! Architecture:
//!   1. Discover a Viture device via hidapi (VID 0x35CA) → get its product ID.
//!   2. Drive the official Viture SDK (glasses.dll) through its full lifecycle:
//!      create → initialize → start → register_imu_pose_callback → open_imu.
//!   3. The SDK fuses the IMU internally and calls our callback with a ready-made
//!      orientation: [roll, pitch, yaw, qw, qx, qy, qz] in NWU frame, in degrees.
//!   4. Convert to Opentrack's pose layout [TX,TY,TZ,Yaw,Pitch,Roll] in radians
//!      and send a 48-byte UDP datagram to Opentrack's "UDP over network" tracker.
//!
//! Only rotation (3DOF) is produced. The Viture Pro's SLAM cameras are not used;
//! native 6DOF devices (Carina/Beast) fall back to 3DOF pose here.

#[macro_use]
mod log;
mod device;
mod gui;
mod viture_sdk;

use std::net::UdpSocket;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::Mutex;

use clap::Parser;

use crate::log::Level;
use crate::viture_sdk::{ImuPoseCallback, IMU_FREQUENCY_MEDIUM, IMU_MODE_POSE, SUCCESS};

/// How often (in samples) to emit a `debug`-level pose line. At ~500 Hz pose
/// reports that is roughly every 0.5 s — enough to see live values without
/// flooding stderr.
const DEBUG_POSE_EVERY: u64 = 250;

/// How often (in samples) to refresh the `--show-pose` console line. The send
/// loop polls at ~250 Hz, so every 25th sample ≈ 10 updates/sec — smooth enough
/// to watch head movement without flicker.
const SHOW_POSE_EVERY: u64 = 25;

/// Latest pose received from the glasses, written by the SDK IMU thread and read
/// by the main loop's send loop. The SDK hands us Euler angles in degrees and a
/// quaternion; we keep the Euler angles (simpler mapping) plus a "fresh" flag.
struct PoseState {
    /// `(roll, pitch, yaw)` in **degrees**, NWU frame.
    euler: [f32; 3],
    fresh: bool,
}

static POSE: Mutex<Option<PoseState>> = Mutex::new(None);
pub(crate) static STOPPED: AtomicBool = AtomicBool::new(false);

/// Recenter request flag: set by the GUI's "Recenter" tray menu item, polled and
/// cleared by the worker thread's send loop. When true, the worker stashes the
/// current pose as the new zero offset.
pub(crate) static RECENTER_REQUESTED: AtomicBool = AtomicBool::new(false);

/// Status snapshot for the GUI to display. Written by the worker thread (feeder)
/// on each send-loop pass and on state changes; read by the GUI inside WM_PAINT.
/// Locked at most a few times per second by the GUI and once per send-iteration
/// by the worker — both trivial, no impact on the hot path.
pub(crate) struct StatusState {
    /// True once the SDK lifecycle reaches `open_imu` (glasses usable).
    pub connected: bool,
    /// Human-readable device label, e.g. `"Pro (PID 0x101D)"`.
    pub device_name: Option<String>,
    /// Last session error, if the worker is in a failed/reconnecting state.
    pub sdk_error: Option<String>,
    /// Last pose sent to Opentrack (yaw, pitch, roll) in degrees, post-recenter.
    /// What the GUI displays every 0.5s.
    pub last_pose_deg: Option<(f32, f32, f32)>,
    /// Monotonic sample counter (for display / liveness).
    pub sample_count: u64,
}

pub(crate) static STATUS: Mutex<StatusState> = Mutex::new(StatusState {
    connected: false,
    device_name: None,
    sdk_error: None,
    last_pose_deg: None,
    sample_count: 0,
});

/// Command-line options.
#[derive(Parser, Debug)]
#[command(
    name = "viture-luma-opentrack",
    version,
    about = "Feed 3DOF head orientation from Viture Pro XR glasses to Opentrack over UDP"
)]
struct Args {
    /// Host running Opentrack.
    #[arg(long, default_value = "127.0.0.1", value_name = "HOST")]
    host: String,

    /// Opentrack UDP tracker port (must match Opentrack's setting).
    #[arg(long, default_value_t = 4242, value_name = "PORT")]
    port: u16,

    /// Log verbosity: `none`, `error`, `verbose` (default), or `debug`.
    ///   none    — silent
    ///   error   — errors only
    ///   verbose — startup, lifecycle, recenter, drops (default)
    ///   debug   — also per-sample pose values from the IMU callback
    #[arg(long, default_value = "verbose", value_name = "LEVEL")]
    log: String,

    /// Print live pose to the console (~10 Hz) so you can see head tracking
    /// working without a second UDP-listener window. Independent of --log.
    /// Format: `yaw=+12.34° pitch=-3.45° roll=+0.56° [raw: y12.34 p-3.45 r0.56]`
    ///   - leading values: post-recenter (what Opentrack receives)
    ///   - [raw:]: the SDK's NWU values before recenter/sign mapping
    #[arg(long, default_value_t = false)]
    show_pose: bool,

    /// If multiple Viture devices are attached, select by 0-based index. By
    /// default the first found device is used.
    #[arg(long, default_value_t = 0)]
    device: usize,

    /// Invert yaw sign (use if left/right is reversed in-game).
    #[arg(long, default_value_t = false)]
    invert_yaw: bool,

    /// Invert pitch sign (use if up/down is reversed in-game).
    #[arg(long, default_value_t = false)]
    invert_pitch: bool,

    /// Invert roll sign (use if tilt is reversed in-game).
    #[arg(long, default_value_t = false)]
    invert_roll: bool,

    #[arg(long, default_value_t = 0.50, value_name = "SEC")]
    double_tap_max: f64,

    /// Run without the GUI/tray (blocking CLI, Ctrl+C to exit). Use under
    /// WinRM/SSH or service contexts where no desktop session exists — a window
    /// and tray icon can't be created there. Behaves exactly like the pre-GUI
    /// build: device discovery → SDK session → UDP send loop, Ctrl+C to stop.
    #[arg(long, default_value_t = false)]
    headless: bool,
}

fn main() {
    let args = Args::parse();

    // Apply the log level before anything else so even startup errors honour it.
    match Level::parse(&args.log) {
        Ok(level) => crate::log::set_level(level),
        Err(e) => {
            eprintln!("[error] {e}");
            std::process::exit(2);
        }
    }

    let socket = UdpSocket::bind("0.0.0.0:0").unwrap_or_else(|e| {
        error!("failed to bind UDP socket: {e}");
        std::process::exit(1);
    });
    let dest = format!("{}:{}", args.host, args.port);
    verbose!("sending pose to udp://{dest}");

    if args.headless {
        run_headless(&args, &socket, &dest);
    } else {
        gui::run_with_gui(&args, &socket, &dest);
    }
}

/// Headless entry point: today's exact CLI behaviour (device discovery → SDK
/// session → blocking send loop, Ctrl+C to stop). Used under WinRM/SSH/service
/// contexts where no desktop session exists.
fn run_headless(args: &Args, socket: &UdpSocket, dest: &str) {
    // Ctrl+C → set the stopped flag so the send loop exits cleanly and we run
    // the SDK teardown. Without this, glasses.dll's background threads would be
    // killed mid-IMU-stream, which can leave the device in a wedged state.
    ctrl_c_handler();

    // NOTE: SDK log-level/hook calls are deliberately omitted. They cause the
    // SDK to exit the process silently when invoked in our context (the call
    // crashes regardless of order relative to create/find_devices). The SDK
    // has a default log level, so we can proceed without them. If we later
    // need SDK diagnostics, we'll route them through a file-based log path
    // instead of the in-process hook.

    // Discover devices.
    let devices = match device::find_devices() {
        Ok(d) => d,
        Err(e) => {
            error!("device discovery error: {e}");
            std::process::exit(1);
        }
    };
    if devices.is_empty() {
        error!(
            "no Viture glasses found (VID 0x{:04X}). Plug them in and retry.",
            device::VITURE_VID
        );
        std::process::exit(1);
    }
    verbose!("found {} Viture device(s):", devices.len());
    for (i, d) in devices.iter().enumerate() {
        verbose!("  [{i}] {} (PID 0x{:04X})", d.name, d.pid);
    }
    let chosen = match devices.get(args.device) {
        Some(d) => d,
        None => {
            error!(
                "--device index {} out of range ({} found)",
                args.device,
                devices.len()
            );
            std::process::exit(1);
        }
    };
    verbose!("using: {} (PID 0x{:04X})", chosen.name, chosen.pid);

    // Run the SDK session. This blocks until Ctrl+C or a fatal error.
    if let Err(e) = run_session(&chosen.pid, args, socket, dest) {
        error!("session error: {e}");
        std::process::exit(1);
    }
}

/// Install a Ctrl+C handler that flips the global STOPPED flag.
fn ctrl_c_handler() {
    // We use a plain flag + polling rather than a channel because the SDK's
    // callback threads are detached and we just need the main loop to notice.
    if let Err(e) = ctrlc::set_handler(|| {
        STOPPED.store(true, Ordering::SeqCst);
    }) {
        verbose!("warning: could not install Ctrl+C handler ({e}); use task kill to stop");
    }
}

/// One full SDK lifecycle for a device. Blocks until STOPPED or error.
pub(crate) fn run_session(
    pid: &i32,
    args: &Args,
    socket: &UdpSocket,
    dest: &str,
) -> Result<(), String> {
    let sdk = viture_sdk::sdk()?;

    // SDK log level + hook were set in main() before device discovery —
    // see the call-order note there. Nothing to do here.

    // --- create ---
    verbose!("SDK: calling create(PID 0x{:04X})…", pid);
    let handle = unsafe { (sdk.create)(*pid) };
    verbose!("SDK: create returned handle null={}", handle.is_null());
    if handle.is_null() {
        return Err(format!(
            "xr_device_provider_create failed for PID 0x{:04X}",
            pid
        ));
    }
    // From here on, ensure teardown runs even on error.
    let result = run_session_inner(sdk, handle, args, socket, dest);

    // --- teardown (always) ---
    // Mirror the demo's full_teardown(): close IMU → stop → shutdown → destroy.
    verbose!("shutting down SDK…");
    unsafe {
        let dev_type = (sdk.get_device_type)(handle);
        // Only GEN1/GEN2 devices opened an IMU stream that needs closing.
        if dev_type == viture_sdk::DEVICE_TYPE_GEN1 || dev_type == viture_sdk::DEVICE_TYPE_GEN2 {
            let rc = (sdk.close_imu)(handle, IMU_MODE_POSE);
            debug!("close_imu rc={rc} ({})", viture_sdk::err_str(rc));
        }
        let rc = (sdk.stop)(handle);
        debug!("stop rc={rc} ({})", viture_sdk::err_str(rc));
        let rc = (sdk.shutdown)(handle);
        debug!("shutdown rc={rc} ({})", viture_sdk::err_str(rc));
        (sdk.destroy)(handle);
    }
    verbose!("SDK shut down.");
    result
}

fn run_session_inner(
    sdk: &viture_sdk::Sdk,
    handle: viture_sdk::Handle,
    args: &Args,
    socket: &UdpSocket,
    dest: &str,
) -> Result<(), String> {
    let dev_type = unsafe { (sdk.get_device_type)(handle) };
    verbose!(
        "device type: {}",
        viture_sdk::Sdk::device_type_label(dev_type)
    );

    // Carina / native-DOF devices need extra setup (DOF selection, camera
    // registration) that's beyond a simple 3DOF feeder. The Viture Pro is GEN2,
    // so this path isn't exercised, but we guard anyway to avoid calling APIs
    // that would return NOT_SUPPORTED.
    if dev_type == viture_sdk::DEVICE_TYPE_CARINA {
        verbose!(
            "warning: this is a Carina device (6DOF-capable). This feeder uses the\n\
             3DOF pose callback path, which Carina may not populate. For full\n\
             6DOF you'd need the gl_pose_carina polling API, not implemented here."
        );
    }

    // --- initialize ---
    let rc = unsafe { (sdk.initialize)(handle, std::ptr::null(), std::ptr::null()) };
    debug!("initialize rc={rc} ({})", viture_sdk::err_str(rc));
    if rc != SUCCESS {
        return Err(format!(
            "initialize failed: {} ({})",
            rc,
            viture_sdk::err_str(rc)
        ));
    }

    // --- register state callback (required before start; we pass a no-op) ---
    let rc = unsafe { (sdk.register_state_callback)(handle, noop_state_callback) };
    debug!(
        "register_state_callback rc={rc} ({})",
        viture_sdk::err_str(rc)
    );
    if rc != SUCCESS {
        return Err(format!(
            "register_state_callback failed: {} ({})",
            rc,
            viture_sdk::err_str(rc)
        ));
    }

    // --- start ---
    // NOTE: register_imu_pose_callback is deliberately called AFTER start and
    // BEFORE open_imu, matching the official demo's order. Registering the pose
    // callback before start caused the callback to never fire (all-zero pose
    // datagrams) — the SDK appears to capture the callback pointer at start()
    // time, like it does for the Carina stereo callback. The header only
    // requires the callback be set "before open_imu", which both orders satisfy,
    // but only the post-start order actually delivers data.
    let rc = unsafe { (sdk.start)(handle) };
    debug!("start rc={rc} ({})", viture_sdk::err_str(rc));
    if rc != SUCCESS {
        return Err(format!(
            "start failed: {} ({})",
            rc,
            viture_sdk::err_str(rc)
        ));
    }

    // --- register IMU pose callback (after start, before open_imu) ---
    let rc = unsafe { (sdk.register_imu_pose_callback)(handle, imu_pose_callback) };
    debug!(
        "register_imu_pose_callback rc={rc} ({})",
        viture_sdk::err_str(rc)
    );
    if rc != SUCCESS {
        return Err(format!(
            "register_imu_pose_callback failed: {} ({})",
            rc,
            viture_sdk::err_str(rc)
        ));
    }

    // --- open IMU in POSE mode ---
    let rc = unsafe { (sdk.open_imu)(handle, IMU_MODE_POSE, IMU_FREQUENCY_MEDIUM) };
    debug!("open_imu rc={rc} ({})", viture_sdk::err_str(rc));
    if rc != SUCCESS {
        return Err(format!(
            "open_imu failed: {} ({})",
            rc,
            viture_sdk::err_str(rc)
        ));
    }
    verbose!("IMU streaming (POSE mode, 120 Hz). Pose → udp://{dest}");

    // Reset any stale pose.
    *POSE.lock().unwrap() = None;

    // Mark the device as connected for the GUI status display.
    {
        let mut st = STATUS.lock().unwrap();
        st.connected = true;
        st.sdk_error = None;
    }

    // Recenter offset: subtracted from each sample so the first received pose
    // becomes the zero/neutral pose. Populated on the first sample, and
    // re-stashed whenever the GUI requests a recenter.
    let mut recenter: Option<[f32; 3]> = None;
    let mut active_yaw_drift = 0.0_f64;
    let mut drift_deg = 0.0_f64;
    let mut last_tick = std::time::Instant::now();
    let mut old_rpy = [0.0_f64; 3];
    let mut has_old = false;
    let mut calm_s = 0.0_f64;
    let mut knock_at: Option<std::time::Instant> = None;
    let mut tap_cooldown = std::time::Instant::now();
    let mut settle_at: Option<std::time::Instant> = None;

    // Monotonic sample counter, used to throttle debug output (every Nth sample).
    let sample_n = AtomicU64::new(0);

    // --- main send loop ---
    // We poll the shared pose at ~250 Hz (Opentrack's native rate) and send a
    // datagram whenever fresh data has arrived since the last send.
    let loop_interval = std::time::Duration::from_millis(4);
    while !STOPPED.load(Ordering::SeqCst) {
        // If the GUI requested a recenter, re-stash the next pose as the offset.
        if RECENTER_REQUESTED.swap(false, Ordering::SeqCst) {
            recenter = None; // forces re-init on the next sample
            verbose!("recenter requested");
        }

        let mut next_pose: Option<[f32; 3]> = None;
        {
            let mut guard = POSE.lock().unwrap();
            if let Some(state) = guard.as_mut() {
                if state.fresh {
                    next_pose = Some(state.euler);
                    state.fresh = false;
                }
            }
        }

        if let Some(euler) = next_pose {
            // Initialise recenter on first sample (or after a recenter request).
            if recenter.is_none() {
                recenter = Some(euler);
                drift_deg = 0.0;
                calm_s = 0.0;
                has_old = false;
                knock_at = None;
            }
            let off = recenter.unwrap();

            // Convert NWU degrees → Opentrack pose (DEGREES), applying sign conventions.
            //
            // IMPORTANT: Opentrack's internal pose convention is DEGREES, not radians.
            // Verified against opentrack's own trackers (e.g. tracker-pt does
            // `data[Yaw] = rad2deg * alpha` where rad2deg = 180/PI). Sending radians
            // (our earlier assumption) caused a ~57× compression: a 45° turn arrived
            // as 0.785 rad, which Opentrack read as 0.785° ≈ 1°. So we pass degrees
            // straight through — the SDK already delivers Euler angles in degrees.
            //
            // SDK pose layout: [roll, pitch, yaw] degrees, NWU frame.
            //   - NWU yaw: positive = turn left  → Opentrack yaw positive = left, OK
            //   - NWU pitch: positive = look DOWN → Opentrack pitch positive = up,
            //     so we NEGATE pitch (matches the official demo, main.cpp line ~651).
            //   - roll kept as-is; flip if needed via --invert-roll.
            let mut yaw = -(euler[2] - off[2]);
            let mut pitch = -(euler[1] - off[1]);
            let mut roll = -(euler[0] - off[0]);

            if args.invert_yaw {
                yaw = -yaw;
            }
            if args.invert_pitch {
                pitch = -pitch;
            }
            if args.invert_roll {
                roll = -roll;
            }

            let now = std::time::Instant::now();
            let dt = now
                .duration_since(last_tick)
                .as_secs_f64()
                .clamp(0.001, 0.2);
            last_tick = now;
            let mut raw_y = yaw as f64;
            let mut raw_p = pitch as f64;
            let mut raw_r = roll as f64;
            if has_old {
                let wy = (((raw_y - old_rpy[0]) + 180.0).rem_euclid(360.0) - 180.0) / dt;
                let wp = (raw_p - old_rpy[1]) / dt;
                let wr = (raw_r - old_rpy[2]) / dt;
                let jerk = wp.abs().max(wr.abs());
                thread_local! {
                    static PREV_V: std::cell::Cell<f64> = const { std::cell::Cell::new(0.0) };
                }
                let prev = PREV_V.replace(jerk);
                let spike = (jerk - prev).abs();
                let cooled = now.duration_since(tap_cooldown).as_secs_f64() > 1.5;
                if prev < 15.0 && spike > 50.0 && cooled {
                    match knock_at.map(|t| now.duration_since(t).as_secs_f64()) {
                        Some(s) if s < 0.12 => {}
                        Some(span) if span <= args.double_tap_max => {
                            let wait = std::time::Duration::from_millis(250);
                            settle_at = Some(now + wait);
                            knock_at = None;
                            tap_cooldown = now;
                            calm_s = 0.0;
                            verbose!("[tap] recenter detected ({span:.3}s) spike={spike:.1}");
                        }
                        Some(s) if s <= 1.0 => {
                            knock_at = Some(now);
                            verbose!("[tap] too late ({s:.3}s), spike={spike:.1}");
                        }
                        _ => {
                            knock_at = Some(now);
                            verbose!("[tap] 1st tap spike={spike:.1} (prev={prev:.1})");
                        }
                    }
                }
                if wp.abs() < 2.5 && wr.abs() < 2.5 && wy.abs() < 2.0 {
                    calm_s = (calm_s + dt).min(3.0);
                    if calm_s >= 0.3 {
                        if let Some(t) = settle_at.take() {
                            let started = t - std::time::Duration::from_millis(250);
                            let waited = now.duration_since(started).as_secs_f64();
                            (recenter, drift_deg) = (Some(euler), 0.0);
                            (yaw, pitch, roll) = (0.0, 0.0, 0.0);
                            (raw_y, raw_p, raw_r) = (0.0, 0.0, 0.0);
                            calm_s = 0.0;
                            verbose!("[tap] recenter applied ({waited:.3}s)");
                        }
                thread_local! {
                    static WIN: std::cell::Cell<Option<(std::time::Instant, f64)>> =
                        const { std::cell::Cell::new(None) };
                    static PREV_DRIFT: std::cell::Cell<f64> =
                        const { std::cell::Cell::new(0.0) };
                }
                if wp.abs() < 2.5 && wr.abs() < 2.5 && wy.abs() < 2.0 {
                    calm_s = (calm_s + dt).min(3.0);
                    if calm_s >= 0.3 {
                        if let Some(t) = settle_at.take() {
                            let started = t - std::time::Duration::from_millis(250);
                            let waited = now.duration_since(started).as_secs_f64();
                            (recenter, drift_deg) = (Some(euler), 0.0);
                            (yaw, pitch, roll) = (0.0, 0.0, 0.0);
                            (raw_y, raw_p, raw_r) = (0.0, 0.0, 0.0);
                            calm_s = 0.0;
                            WIN.set(None);
                            verbose!("[tap] recenter applied ({waited:.3}s)");
                        } else {
                            let (t0, y0) = WIN.get().unwrap_or_else(|| {
                                WIN.set(Some((now, raw_y)));
                                (now, raw_y)
                            });
                            let span = now.duration_since(t0).as_secs_f64();
                            if span >= 0.25 {
                                let dy = ((raw_y - y0) + 180.0).rem_euclid(360.0) - 180.0;
                                active_yaw_drift += 0.05 * (dy / span - active_yaw_drift);
                                WIN.set(Some((now, raw_y)));
                            }
                            if (active_yaw_drift - PREV_DRIFT.get()).abs() >= 0.01 {
                                PREV_DRIFT.set(active_yaw_drift);
                                verbose!("[bias] drift={active_yaw_drift:+.4} deg/s");
                            }
                        }
                    }
                } else if wp.abs() > 10.0 || wr.abs() > 10.0 || wy.abs() > 10.0 {
                    calm_s = 0.0;
                    WIN.set(None);
                } else {
                    calm_s = (calm_s - dt).max(0.0);
                    WIN.set(None);
                }
            }
            old_rpy = [raw_y, raw_p, raw_r];
            has_old = true;
            drift_deg += active_yaw_drift * dt;
            yaw = (((yaw as f64 - drift_deg) + 180.0).rem_euclid(360.0) - 180.0) as f32;

            // Opentrack Axis order: [TX, TY, TZ, Yaw, Pitch, Roll]. 3DOF → zeros.
            let pose: [f64; 6] = [0.0, 0.0, 0.0, yaw as f64, pitch as f64, roll as f64];
            send_pose(socket, dest, &pose);

            // Update the GUI-facing status snapshot. Held only briefly; the GUI
            // reads it inside WM_PAINT/WM_TIMER. yaw/pitch/roll here are already
            // in degrees (post-recenter, post-invert) — what Opentrack received.
            let n = sample_n.fetch_add(1, Ordering::Relaxed);
            if let Ok(mut st) = STATUS.lock() {
                st.last_pose_deg = Some((yaw, pitch, roll));
                st.sample_count = n;
            }

            // --show-pose: print a live, single-line-updating pose readout to
            // the console (~10 Hz) so head tracking is visible without a second
            // UDP-listener window. Uses \r to refresh the same line in place.
            // (yaw/pitch/roll are degrees now, so no .to_degrees() conversion.)
            if args.show_pose && n.is_multiple_of(SHOW_POSE_EVERY) {
                eprint!(
                    "\ryaw={:+7.2}° pitch={:+7.2}° roll={:+7.2}°  [raw: y{:7.2} p{:7.2} r{:7.2}]   ",
                    yaw, pitch, roll,
                    euler[2] - off[2], euler[1] - off[1], euler[0] - off[0]
                );
            }

            // Throttled per-sample debug: log every Nth pose so live values
            // are visible without flooding stderr at ~500 Hz.
            if n.is_multiple_of(DEBUG_POSE_EVERY) {
                debug!(
                    "pose #{n} yaw={:+.2}° pitch={:+.2}° roll={:+.2}° (raw: r{:+.2} p{:+.2} y{:+.2})",
                    yaw, pitch, roll, euler[0], euler[1], euler[2]
                );
            }
        }

        std::thread::sleep(loop_interval);
    }

    // Leaving the send loop: mark disconnected for the GUI.
    {
        let mut st = STATUS.lock().unwrap();
        st.connected = false;
    }

    Ok(())
}

/// Pack 6 f64 pose values into a 48-byte native-endian datagram and send it.
/// Opentrack's tracker-udp memcpys `sizeof(double[6])` straight into a `double[6]`,
/// so native (little-endian on x86/x64 Windows) byte order is correct.
fn send_pose(socket: &UdpSocket, dest: &str, pose: &[f64; 6]) {
    let mut buf = [0u8; 48];
    for (i, v) in pose.iter().enumerate() {
        buf[i * 8..i * 8 + 8].copy_from_slice(&v.to_ne_bytes());
    }
    if let Err(e) = socket.send_to(&buf, dest) {
        error!("udp send error: {e}");
    }
}

// ---- SDK callbacks ----------------------------------------------------------
//
// These are called from the SDK's internal IMU thread. They must be
// `extern "C"`, non-panicking, and minimal — just stash data and return.

/// `LogHook`: forwards SDK log lines to our stderr with an `[sdk]` prefix.
/// Runs on whatever thread the SDK logs from; keep it tiny and allocation-free
/// where possible. This is essential for diagnosing device-rejection failures,
/// which the SDK otherwise swallows.
#[allow(dead_code)]
unsafe extern "C" fn sdk_log_hook(level: i32, tag: *const i8, message: *const i8) {
    use std::borrow::Cow;
    use std::ffi::CStr;
    let tag_str: Cow<str> = if tag.is_null() {
        Cow::Borrowed("")
    } else {
        CStr::from_ptr(tag).to_string_lossy()
    };
    let msg_str: Cow<str> = if message.is_null() {
        Cow::Borrowed("")
    } else {
        CStr::from_ptr(message).to_string_lossy()
    };
    let level_label = match level {
        1 => "ERROR",
        2 => "INFO",
        3 => "DEBUG",
        _ => "LOG",
    };
    eprintln!("[sdk:{level_label}] {tag_str} {msg_str}");
}

/// `GlassStateCallback` no-op. The demo uses this for brightness/volume/film
/// change notifications; we don't act on them, but the SDK expects a callback
/// (or none) registered before start.
unsafe extern "C" fn noop_state_callback(_id: i32, _value: i32) {}

/// `VitureImuPoseCallback`: receives `[roll, pitch, yaw, qw, qx, qy, qz]` from
/// the SDK, in NWU frame, Euler angles in degrees. We keep only the Euler triple.
unsafe extern "C" fn imu_pose_callback(data: *const f32, _timestamp: u64) {
    // Dereference the 7-float buffer the SDK handed us.
    if data.is_null() {
        return;
    }
    let euler = [*data.add(0), *data.add(1), *data.add(2)];
    if let Ok(mut guard) = POSE.lock() {
        let state = guard.get_or_insert(PoseState {
            euler,
            fresh: false,
        });
        state.euler = euler;
        state.fresh = true;
    }
}

// Keep the callback type referenced so the FFI signature stays honest even if
// `register_imu_pose_callback`'s generic form were to change.
const _: ImuPoseCallback = imu_pose_callback;
