//! GUI entry point: a small Win32 status window + system-tray icon.
//!
//! Threading model:
//!   - **Main thread**: runs the Win32 message pump (GetMessage/DispatchMessage),
//!     owns the tray icon and the status window. Must never block — the tray
//!     becomes unresponsive if it does.
//!   - **Worker thread** (spawned here): the feeder — device discovery, SDK
//!     lifecycle, and the 250 Hz UDP send loop (all in `main.rs::run_session`).
//!   - **SDK IMU thread**: the SDK's own internal thread, calls our pose callback.
//!
//! The worker writes `STATUS` (connected/error/last-pose) on each send pass;
//! the window reads it inside WM_PAINT, triggered by a 500 ms timer.

use std::ffi::c_void;
use std::net::UdpSocket;
use std::sync::atomic::Ordering;
use std::thread;

use tray_icon::menu::{Menu, MenuEvent, MenuId, MenuItem, PredefinedMenuItem};
use tray_icon::{MouseButton, MouseButtonState, TrayIconEvent};

use crate::{Args, RECENTER_REQUESTED, STATUS, STOPPED};

use windows_sys::Win32::Foundation::{HINSTANCE, HWND, LPARAM, LRESULT, RECT, WPARAM};
use windows_sys::Win32::Graphics::Gdi::{
    BeginPaint, DrawTextW, EndPaint, InvalidateRect, UpdateWindow, DT_LEFT, DT_WORDBREAK,
    PAINTSTRUCT,
};
use windows_sys::Win32::System::LibraryLoader::GetModuleHandleW;
use windows_sys::Win32::UI::WindowsAndMessaging::*;

// --- Constants --------------------------------------------------------------

/// Null-terminated UTF-16 window class name.
const CLASS_NAME: &[u16] = &utf16("VitureProOpentrackClass");
/// Null-terminated UTF-16 window title.
const WINDOW_TITLE: &[u16] = &utf16("Viture Pro Opentrack");
const TIMER_ID: usize = 1;
const TIMER_MS: u32 = 500; // pose refresh interval

// Custom messages forwarded from tray-icon event handlers into our WindowProc.
const WM_APP_TRAY_CLICKED: u32 = WM_APP + 1;
const WM_APP_MENU_EVENT: u32 = WM_APP + 2;

// --- Public entry point -----------------------------------------------------

/// Spawn the feeder on a worker thread, then run the GUI (tray + window) on the
/// main thread. Returns when the user quits via the tray menu.
pub(crate) fn run_with_gui(args: &Args, socket: &UdpSocket, dest: &str) {
    set_dest_display(dest);

    // thread::scope lets the worker borrow args/socket/dest from our stack
    // safely. We join the worker after the GUI exits so SDK teardown completes
    // (close_imu → stop → shutdown → destroy) before process exit.
    thread::scope(|s| {
        let handle = s.spawn(|| {
            run_feeder_loop(args, socket, dest);
        });

        // Run the GUI on this (main) thread. Blocks until the user quits.
        run_message_loop();

        // Signal the worker to stop and wait for it so SDK teardown completes.
        STOPPED.store(true, Ordering::SeqCst);
        let _ = handle.join();
    });
}

/// The feeder's outer loop: device discovery → run_session, retry on failure
/// every 2s. Mirrors the headless mode's reconnect behaviour, but surfaces
/// errors into STATUS.sdk_error so the GUI can show why we're not connected.
fn run_feeder_loop(args: &Args, socket: &UdpSocket, dest: &str) {
    loop {
        if STOPPED.load(Ordering::SeqCst) {
            break;
        }

        let devices = match crate::device::find_devices() {
            Ok(d) => d,
            Err(e) => {
                set_status_error(format!("device discovery error: {e}"));
                if !sleep_interruptible(2) {
                    break;
                }
                continue;
            }
        };
        if devices.is_empty() {
            set_status_error(format!(
                "no Viture glasses found (VID 0x{:04X}). Plug them in.",
                crate::device::VITURE_VID
            ));
            if !sleep_interruptible(2) {
                break;
            }
            continue;
        }
        let chosen = match devices.get(args.device) {
            Some(d) => d,
            None => {
                set_status_error(format!(
                    "--device index {} out of range ({} found)",
                    args.device,
                    devices.len()
                ));
                if !sleep_interruptible(2) {
                    break;
                }
                continue;
            }
        };

        if let Ok(mut st) = STATUS.lock() {
            st.device_name = Some(format!("{} (PID 0x{:04X})", chosen.name, chosen.pid));
        }

        match crate::run_session(&chosen.pid, args, socket, dest) {
            Ok(()) => break,
            Err(e) => {
                set_status_error(format!("session ended: {e}"));
                if !sleep_interruptible(2) {
                    break;
                }
            }
        }
    }
}

fn set_status_error(msg: String) {
    if let Ok(mut st) = STATUS.lock() {
        st.connected = false;
        st.sdk_error = Some(msg.clone());
    }
    eprintln!("[error] {msg}");
}

/// Sleep `secs` seconds, returning early (false) if STOPPED was requested.
fn sleep_interruptible(secs: u64) -> bool {
    let deadline = std::time::Instant::now() + std::time::Duration::from_secs(secs);
    while std::time::Instant::now() < deadline {
        if STOPPED.load(Ordering::SeqCst) {
            return false;
        }
        std::thread::sleep(std::time::Duration::from_millis(100));
    }
    true
}

// --- Win32 message pump + window --------------------------------------------

/// State held across WindowProc calls. Stored in the window's GWLP_USERDATA.
struct GuiState {
    #[allow(dead_code)]
    hwnd: HWND,
    menu_show: MenuId,
    menu_hide: MenuId,
    menu_recenter: MenuId,
    menu_quit: MenuId,
}

fn run_message_loop() {
    unsafe {
        let hinst = get_module_handle();

        let wc = WNDCLASSW {
            style: CS_HREDRAW | CS_VREDRAW,
            lpfnWndProc: Some(window_proc),
            hInstance: hinst,
            lpszClassName: CLASS_NAME.as_ptr(),
            hCursor: LoadCursorW(std::ptr::null_mut(), IDC_ARROW),
            // COLOR_WINDOW+1 (=6) is the system "window background" brush.
            hbrBackground: 6 as *mut c_void,
            cbClsExtra: 0,
            cbWndExtra: 0,
            hIcon: std::ptr::null_mut(),
            lpszMenuName: std::ptr::null(),
        };
        if RegisterClassW(&wc) == 0 {
            eprintln!("[error] RegisterClassW failed");
            return;
        }

        let hwnd = CreateWindowExW(
            0,
            CLASS_NAME.as_ptr(),
            WINDOW_TITLE.as_ptr(),
            WS_OVERLAPPEDWINDOW,
            CW_USEDEFAULT,
            CW_USEDEFAULT,
            340,
            200,
            std::ptr::null_mut(),
            std::ptr::null_mut(),
            hinst,
            std::ptr::null(),
        );
        if hwnd.is_null() {
            eprintln!("[error] CreateWindowExW failed");
            return;
        }

        // Build the tray icon menu.
        let menu = Menu::new();
        let mi_show = MenuItem::new("Show", true, None);
        let mi_hide = MenuItem::new("Hide", true, None);
        let mi_recenter = MenuItem::new("Recenter", true, None);
        let mi_quit = MenuItem::new("Quit", true, None);
        let menu_show = mi_show.id().clone();
        let menu_hide = mi_hide.id().clone();
        let menu_recenter = mi_recenter.id().clone();
        let menu_quit = mi_quit.id().clone();
        let _ = menu.append(&mi_show);
        let _ = menu.append(&mi_hide);
        let _ = menu.append(&PredefinedMenuItem::separator());
        let _ = menu.append(&mi_recenter);
        let _ = menu.append(&PredefinedMenuItem::separator());
        let _ = menu.append(&mi_quit);

        // Create the tray icon (must be on the message-pump thread).
        let _tray = tray_icon::TrayIconBuilder::new()
            .with_menu(Box::new(menu))
            .with_tooltip("Viture Pro Opentrack")
            .with_icon(make_icon())
            .build();

        let state = Box::new(GuiState {
            hwnd,
            menu_show,
            menu_hide,
            menu_recenter,
            menu_quit,
        });
        SetWindowLongPtrW(hwnd, GWLP_USERDATA, Box::into_raw(state) as isize);

        // tray-icon delivers events through global handlers (on an internal
        // thread). Forward them into our WindowProc as custom messages.
        TrayIconEvent::set_event_handler(Some(|event: TrayIconEvent| {
            if let TrayIconEvent::Click {
                button: MouseButton::Left,
                button_state: MouseButtonState::Up,
                ..
            } = event
            {
                post_to_hwnd(WM_APP_TRAY_CLICKED);
            }
        }));
        MenuEvent::set_event_handler(Some(|event: MenuEvent| {
            // Stash the id and post ourselves a message to dispatch it on the
            // GUI thread (menu items touch window state; safer than racing).
            if let Ok(mut id) = LAST_MENU_ID.lock() {
                *id = Some(event.id.clone());
            }
            post_to_hwnd(WM_APP_MENU_EVENT);
        }));

        ShowWindow(hwnd, SW_SHOW);
        UpdateWindow(hwnd);
        SetTimer(hwnd, TIMER_ID, TIMER_MS, None);

        let mut msg: MSG = std::mem::zeroed();
        while GetMessageW(&mut msg, std::ptr::null_mut(), 0, 0) > 0 {
            let _ = TranslateMessage(&msg);
            DispatchMessageW(&msg);
        }

        KillTimer(hwnd, TIMER_ID);
        DestroyWindow(hwnd);
        UnregisterClassW(CLASS_NAME.as_ptr(), hinst);
    }
}

/// Where the last menu event's id is stashed by the global handler, read by
/// WindowProc to dispatch Show/Hide/Recenter/Quit.
static LAST_MENU_ID: std::sync::Mutex<Option<MenuId>> = std::sync::Mutex::new(None);

/// Post a custom message to our status window. Used by tray-icon's global event
/// handlers (which run on an internal thread) to bounce events into our pump.
fn post_to_hwnd(msg: u32) {
    unsafe {
        let hwnd = FindWindowW(CLASS_NAME.as_ptr(), std::ptr::null());
        if !hwnd.is_null() {
            PostMessageW(hwnd, msg, 0, 0);
        }
    }
}

unsafe extern "system" fn window_proc(
    hwnd: HWND,
    msg: u32,
    wparam: WPARAM,
    lparam: LPARAM,
) -> LRESULT {
    match msg {
        WM_PAINT => {
            let mut ps: PAINTSTRUCT = std::mem::zeroed();
            let hdc = BeginPaint(hwnd, &mut ps);
            if !hdc.is_null() {
                paint_status(hdc as isize);
                EndPaint(hwnd, &ps);
            }
            0
        }

        WM_TIMER => {
            InvalidateRect(hwnd, std::ptr::null(), 1);
            0
        }

        WM_CLOSE => {
            // Minimize-to-tray: hide instead of destroying. The process keeps
            // running and Opentrack keeps receiving pose.
            ShowWindow(hwnd, SW_HIDE);
            0
        }

        WM_QUERYENDSESSION => 1,

        WM_DESTROY => {
            let ptr = GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *mut GuiState;
            if !ptr.is_null() {
                drop(Box::from_raw(ptr));
                SetWindowLongPtrW(hwnd, GWLP_USERDATA, 0);
            }
            0
        }

        WM_APP_TRAY_CLICKED => {
            if IsWindowVisible(hwnd) != 0 {
                ShowWindow(hwnd, SW_HIDE);
            } else {
                ShowWindow(hwnd, SW_SHOW);
                let _ = SetForegroundWindow(hwnd);
            }
            0
        }

        WM_APP_MENU_EVENT => {
            let id_opt = LAST_MENU_ID.lock().ok().and_then(|mut g| g.take());
            let state_ptr = GetWindowLongPtrW(hwnd, GWLP_USERDATA) as *const GuiState;
            if let (Some(id), true) = (id_opt, !state_ptr.is_null()) {
                if id == (*state_ptr).menu_quit {
                    STOPPED.store(true, Ordering::SeqCst);
                    DestroyWindow(hwnd);
                    PostQuitMessage(0);
                } else if id == (*state_ptr).menu_show {
                    ShowWindow(hwnd, SW_SHOW);
                    let _ = SetForegroundWindow(hwnd);
                } else if id == (*state_ptr).menu_hide {
                    ShowWindow(hwnd, SW_HIDE);
                } else if id == (*state_ptr).menu_recenter {
                    RECENTER_REQUESTED.store(true, Ordering::SeqCst);
                }
            }
            0
        }

        _ => DefWindowProcW(hwnd, msg, wparam, lparam),
    }
}

/// Render the status text into the window's client area.
unsafe fn paint_status(hdc: isize) {
    let text: String = match STATUS.lock() {
        Ok(st) => {
            let dev = st.device_name.clone().unwrap_or_else(|| "—".to_string());
            let conn = if st.connected {
                "Connected"
            } else {
                "Disconnected"
            };
            let pose_line = match st.last_pose_deg {
                Some((y, p, r)) => {
                    format!(
                        "Yaw:   {:+7.2} deg\r\nPitch: {:+7.2} deg\r\nRoll:  {:+7.2} deg",
                        y, p, r
                    )
                }
                None => "Yaw:    --\r\nPitch:  --\r\nRoll:   --".to_string(),
            };
            let err_line = match &st.sdk_error {
                Some(e) => format!("\r\nError: {}", truncate(e, 50)),
                None => String::new(),
            };
            format!(
                "{}   [{}]\r\n\r\n{}\r\n\r\nSamples: {}   Dest: udp://{}{}",
                dev,
                conn,
                pose_line,
                st.sample_count,
                dest_string(),
                err_line,
            )
        }
        Err(_) => "(status locked)".to_string(),
    };
    let mut rect = RECT {
        left: 10,
        top: 10,
        right: 320,
        bottom: 180,
    };
    let w: Vec<u16> = text.encode_utf16().chain(std::iter::once(0)).collect();
    DrawTextW(
        hdc as *mut c_void,
        w.as_ptr(),
        -1,
        &mut rect,
        DT_LEFT | DT_WORDBREAK,
    );
}

/// The Opentrack destination string for display, set once at startup.
static DEST_DISPLAY: std::sync::OnceLock<String> = std::sync::OnceLock::new();
fn set_dest_display(s: &str) {
    let _ = DEST_DISPLAY.set(s.to_string());
}
fn dest_string() -> &'static str {
    DEST_DISPLAY.get().map(|s| s.as_str()).unwrap_or("?")
}

fn truncate(s: &str, n: usize) -> &str {
    if s.len() > n {
        &s[..n]
    } else {
        s
    }
}

// --- Icon -------------------------------------------------------------------

/// A small in-memory placeholder icon (solid dark-blue square) so the tray has
/// something without shipping a .ico file.
fn make_icon() -> tray_icon::Icon {
    let (w, h) = (32u32, 32u32);
    let rgba: Vec<u8> = (0..(w * h))
        .flat_map(|_| [0x33u8, 0x66, 0xAA, 0xFF])
        .collect();
    match tray_icon::Icon::from_rgba(rgba, w, h) {
        Ok(ic) => ic,
        // Fallback: a 1x1 transparent pixel. Never fails.
        Err(_) => tray_icon::Icon::from_rgba(vec![0, 0, 0, 0], 1, 1)
            .expect("1x1 icon construction cannot fail"),
    }
}

// --- Win32 FFI helpers ------------------------------------------------------

unsafe fn get_module_handle() -> HINSTANCE {
    // Passing NULL returns the handle of the .exe that created the process —
    // which is us, and is what registers the window class.
    GetModuleHandleW(std::ptr::null())
}

/// Build a null-terminated UTF-16 string as a fixed-size array (compile-time).
const fn utf16(s: &str) -> [u16; 64] {
    let bytes = s.as_bytes();
    let mut out = [0u16; 64];
    let mut i = 0;
    while i < bytes.len() && i < 63 {
        out[i] = bytes[i] as u16;
        i += 1;
    }
    out
}
