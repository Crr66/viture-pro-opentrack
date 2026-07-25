//! Device discovery for Viture glasses.
//!
//! Mirrors the official demo's `find_viture_devices()`: enumerate HID devices
//! with Viture's vendor ID (`0x35CA`), and return the product IDs the SDK
//! recognises. We only do *discovery* here — the SDK's `glasses.dll` opens and
//! owns the actual device handle once we hand it a PID.

use crate::viture_sdk;

/// Viture's USB vendor ID (confirmed in the official SDK demo source).
pub const VITURE_VID: u16 = 0x35CA;

/// A connected Viture device: its product ID plus the market name the SDK
/// reports for it (e.g. "Pro", "Pro XR", "One").
#[derive(Debug, Clone)]
pub struct VitureDevice {
    pub pid: i32,
    pub name: String,
}

/// Find all connected Viture glasses recognised by the SDK.
///
/// Uses hidapi to enumerate the HID bus and the SDK's
/// `xr_device_provider_is_product_id_valid` to filter to real Viture PIDs.
/// Falls back gracefully if hidapi isn't available (Windows HID almost always
/// is) by returning an empty list rather than crashing.
pub fn find_devices() -> Result<Vec<VitureDevice>, String> {
    let sdk = viture_sdk::sdk()?;

    let mut pids: Vec<i32> = Vec::new();

    // HID enumeration. We never open the device — we just need the PID list.
    if let Ok(api) = hidapi::HidApi::new() {
        for dev in api.device_list() {
            if dev.vendor_id() != VITURE_VID {
                continue;
            }
            let pid = dev.product_id() as i32;
            // Validity check via the SDK (rules out non-glasses interfaces on
            // the same VID, e.g. the camera interface on Luma models).
            let valid = unsafe { (sdk.is_product_id_valid)(pid) };
            if valid == 1 && !pids.contains(&pid) {
                pids.push(pid);
            }
        }
    } else {
        verbose!("warning: hidapi init failed; cannot enumerate HID devices");
    }

    // Resolve market names for each PID for a friendlier UX.
    let mut out = Vec::with_capacity(pids.len());
    for pid in pids {
        let name = market_name(sdk, pid);
        out.push(VitureDevice { pid, name });
    }
    Ok(out)
}

/// Ask the SDK for the human-readable market name of a product ID.
fn market_name(sdk: &viture_sdk::Sdk, pid: i32) -> String {
    let mut buf = [0i8; 64];
    let mut len: i32 = buf.len() as i32;
    // Safety: buf is owned, len points to a valid i32. The SDK writes a
    // null-terminated string into buf no longer than *length.
    unsafe {
        (sdk.get_market_name)(pid, buf.as_mut_ptr().cast(), &mut len as *mut i32);
    }
    if len <= 0 {
        return format!("PID 0x{:04X}", pid);
    }
    // Convert the C string (i8 buffer) to a Rust String, stopping at NUL.
    let bytes: Vec<u8> = buf
        .iter()
        .take(len as usize)
        .take_while(|&&c| c != 0)
        .map(|&c| c as u8)
        .collect();
    String::from_utf8_lossy(&bytes).into_owned()
}
