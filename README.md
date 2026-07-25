# viture-pro-opentrack

Feeds **3DOF head orientation** (yaw / pitch / roll) from **Viture Pro XR** glasses into
[Opentrack](https://github.com/opentrack/opentrack) over UDP, on Windows.

A standalone Rust binary that drives the official Viture SDK (`glasses.dll`) and sends a
6-double pose datagram to Opentrack's built-in **"UDP over network"** tracker. Not an
Opentrack plugin.

```
 Viture Pro ──USB──▶ viture-pro-opentrack.exe ──UDP 4242──▶ Opentrack ──▶ game
   (VID 0x35CA)        (official glasses.dll,
                        pre-fused pose callback)
```

## How it works

Unlike raw-IMU glasses (Nreal, Rokid), the **Viture SDK fuses the IMU internally** and
delivers a ready-made orientation, so this feeder does no sensor fusion of its own:

1. **Discover** — hidapi enumerates the HID bus for VID `0x35CA` (Viture's vendor ID);
   the SDK's `xr_device_provider_is_product_id_valid` filters to recognised glasses PIDs.
2. **Open** — drive the SDK lifecycle: `create(pid)` → `initialize` →
   `register_state_callback` → `register_imu_pose_callback` → `start` →
   `open_imu(MODE_POSE, 500 Hz)`. The glasses' own IMU fusion runs inside `glasses.dll`.
3. **Receive** — the SDK calls our callback with 7 floats: `[roll, pitch, yaw, qw, qx,
   qy, qz]` in **NWU** (North-West-Up) frame, Euler angles in degrees.
4. **Send** — convert to Opentrack's `[TX, TY, TZ, Yaw, Pitch, Roll]` layout in radians
   and emit a 48-byte UDP datagram on every fresh pose sample.

Translation is always zero (3DOF). The Viture Pro has no positional tracking; the SDK's
6DOF Carina API (Luma/Beast models) is out of scope here.

### Sign conventions (NWU → Opentrack)

The SDK's NWU frame differs from what most games expect, so the feeder applies two flips
that match the official Viture demo (`main.cpp`):

| Channel | NWU (SDK) | Mapping | Opentrack out |
|---------|-----------|---------|---------------|
| yaw     | + = turn left | identity | + = left |
| pitch   | + = look **down** | **negate** | + = up |
| roll    | + = tilt right | identity | + = right |

If a channel still comes out reversed in a particular game, override it with the matching
`--invert-*` flag — no rebuild needed.

## Requirements

- **Windows 10/11** x64.
- **Microsoft Visual C++ 2015-2022 Redistributable (x64)** — **hard dependency.**
  `glasses.dll` and `opencv_world4100.dll` are built against a recent MSVCP140 and
  will **access-violate (0xC0000005) inside `MSVCP140.dll`** on a machine with an
  older runtime (e.g. the v14.29 / VS2019 one). If the feeder exits silently right
  after `using: Pro (PID …)`, install the current redistributable:
  https://aka.ms/vs/17/release/vc_redist.x64.exe . (Check the Application event
  log for `Faulting module name: MSVCP140.dll` to confirm.)
- **Viture Pro XR** glasses connected by USB (also works with Viture One / Pro XR;
  any Gen1/Gen2 Viture device the SDK recognises).
- **One-time: the official Viture software run once against the glasses.**
  Brand-new / factory-reset / long-stored glasses can ship in a state where the
  SDK reports `No IMU device found` and the pose callback never fires. Running
  the official Viture Windows app (or mobile SpaceWalker) once against the
  glasses initializes the IMU interface the PC SDK needs. After that one-time
  init, the feeder works on its own. Re-run the official software if the glasses
  ever lose that state (firmware reset, paired to another host, etc.).
- **The official Viture XR Glasses SDK for Windows** — obtain it from the
  [Viture developer portal](https://www.viture.com/developer/glasses-sdk/glasses).
  The feeder loads `glasses.dll` at runtime; you do **not** need the `.lib` import
  library or to compile the SDK.
- **Opentrack** (the standard Windows build).
- **Rust toolchain** (MSVC) to build, or a prebuilt `viture-pro-opentrack.exe`.

## Setup: placing the SDK DLLs

`glasses.dll` links several other DLLs from the SDK and **will not load if any are
missing** — Windows' loader resolves the whole dependency graph up front, even for code
paths you never call. You must copy **all five** runtime DLLs from the SDK's `x86_64/`
folder next to `viture-pro-opentrack.exe`:

```
glasses.dll          ← the SDK itself
libusb-1.0.dll       ← USB access
opencv_world4100.dll ← image processing (linked even if unused here)
glew32.dll           ← OpenGL (linked even if unused here)
carina_vio.dll       ← 6DOF engine for Luma/Beast (linked even if unused here)
```

If you see `glasses.dll could not be loaded …`, you're missing one of these. They're all
in the SDK zip under `x86_64/`.

## Building

```bash
cargo build --release
```

Then copy the five SDK DLLs (see above) into `target\release\` next to the exe. The MSVC
toolchain is required (`rustup default stable-msvc`); if linking fails on `link.exe`,
install the **Visual Studio 2022 Build Tools** with the *Desktop development with C++*
workload.

The build does **not** need the SDK present — `glasses.dll` is loaded at runtime, not at
link time. (The headers under `sdk/include/` are kept for reference only.)

## Configuring Opentrack

1. Open Opentrack.
2. **Input** → **"UDP over network"**.
3. Gear icon next to it → set **Port** to `4242`. Leave the add-yaw/pitch/roll offsets at 0.
4. **Output** → whatever your game needs (freetrack, TrackIR, UDP, mouse, …).
5. **Filter** → light smoothing (Euclidean or Kalman) usually feels good; the feeder
   already gets clean, fused orientation from the glasses.
6. Click **Start**, put the glasses on, and press Opentrack's **Center** hotkey while
   looking forward.

Pose arrives as `[X, Y, Z, Yaw, Pitch, Roll]`. X/Y/Z are always zero (3DOF). The feeder
auto-recenters on the first sample, so the orientation when the stream starts is treated
as neutral; use Opentrack's center hotkey to recenter again at any time.

## Running

```bash
viture-pro-opentrack.exe
```

Common options (`--help` for the full list):

| Flag | Default | Purpose |
|------|---------|---------|
| `--host <HOST>` | `127.0.0.1` | Opentrack host |
| `--port <PORT>` | `4242` | Opentrack UDP tracker port |
| `--log <LEVEL>` | `verbose` | Log verbosity: `none`, `error`, `verbose`, `debug` (see below) |
| `--device <INDEX>` | `0` | Pick among multiple attached Viture devices (0-based) |
| `--invert-yaw` / `--invert-pitch` / `--invert-roll` | off | Flip an axis if reversed in-game |
| `--show-pose` | off | Print live pose to the console (~10 Hz, single refreshing line) so you can see head tracking working without a second UDP-listener window. Independent of `--log`. |

### Log levels

All output goes to **stderr**, one line per event, prefixed with the level for
easy filtering (`2>&1 | grep verb`). Set with `--log <LEVEL>`:

| Level | Shows |
|-------|-------|
| `none` | nothing at all |
| `error` | failures only (DLL load failure, device discovery error, SDK init failures) |
| `verbose` *(default)* | startup, device discovery, SDK lifecycle, reconnects |
| `debug` | also each SDK call's return code (`initialize rc=0`, `start rc=0`, …) and a throttled pose line (yaw/pitch/roll, both adjusted and raw NWU values) roughly every 0.5 s |

To confirm the SDK is delivering pose and inspect the raw NWU values:

```bash
viture-pro-opentrack.exe --log debug 2>trace.log
```

To stop, press **Ctrl+C** — the feeder runs full SDK teardown (close IMU → stop →
shutdown → destroy) so the glasses are left in a clean state.

## Troubleshooting

**`glasses.dll could not be loaded`**
- You're missing one of the five runtime DLLs (see "Setup"). Re-copy all of them from
  the SDK `x86_64/` folder next to the exe.
- Confirm they're in the same directory as `viture-pro-opentrack.exe` (the loader adds
  that directory to its search path automatically, but the DLLs must be there).

**Feeder exits silently right after `using: Pro (PID …)`** (no error, no panic)
- This is the **VC++ runtime version mismatch** signature: `MSVCP140.dll` on this
  machine is too old for the SDK's DLLs and access-violates. Install the current
  [VC++ 2015-2022 x64 Redistributable](https://aka.ms/vs/17/release/vc_redist.x64.exe)
  and retry. Confirm by checking the Application event log for
  `Faulting module name: MSVCP140.dll, Exception code: 0xc0000005`.
- Do **not** reach for a Zadig/WinUSB driver swap — the driver binding is *not* the
  cause (verified: swapping to WinUSB didn't change the symptom; the crash is in the
  C++ runtime, before any device access).

**SDK opens the glasses but no pose flows** (`[E][libglasses] No IMU device found`)
- The SDK loaded and `open_imu` returned success, but `glasses.dll` couldn't locate
  the IMU interface on this device and the pose callback never fires (no UDP
  datagrams). This is a device-state issue, not a feeder bug — Viture's own
  `glasses-demo.exe` fails identically.
- **Fix (confirmed working):** run the **official Viture Windows software once**
  against the glasses. That initializes the IMU interface the PC SDK needs. After
  that one-time init, the feeder works on its own. Re-run the official software
  if the glasses ever lose that state (firmware reset, paired to another host).
- If the SDK no longer logs `No IMU device found` but pose values are still zero,
  see the next entry.

**Pose values are all zero / frozen** (SDK looks healthy, `--show-pose` shows zeros)
- Cause: `register_imu_pose_callback` was called *before* `xr_device_provider_start()`,
  so the SDK captured a stale callback pointer at start time and never delivers real
  data. The feeder fixed this (callback is now registered *after* `start()`), so a
  current build should not exhibit this. If you're running an old build, rebuild.

**`no Viture glasses found (VID 0x35CA)`**
- The glasses aren't enumerating on HID. Plug them in directly (avoid unpowered hubs),
  make sure they're powered on, and retry.
- Close the official Viture app / SpaceWalker if it's running — it may be holding the
  device exclusively.
- Check Device Manager → *Human Interface Devices* for entries under VID `0x35CA`.

**Movement works but an axis is reversed**
- Add `--invert-yaw`, `--invert-pitch`, or `--invert-roll`. Different games expect
  different sign conventions; this is the cleanest fix.

**Pitch feels wrong (up is down)**
- Don't add `--invert-pitch` unless you've confirmed it — the feeder already negates
  pitch to convert from the SDK's NWU (+pitch = down) convention to Opentrack's
  (+pitch = up). Only flip it if the game specifically wants the raw NWU sign.

**Tracking is jittery or lags**
- Raise smoothing in Opentrack's filter settings rather than fighting the data rate.
- The feeder requests 500 Hz pose reports (`IMU_FREQUENCY_HIGH`); if your glasses
  report timing issues, lower the rate by editing `IMU_FREQUENCY_HIGH` in
  `src/viture_sdk.rs` to `IMU_FREQUENCY_MEDIUM` (120 Hz) and rebuild.

**`open_imu failed` / IMU never delivers pose**
- A few SDK releases had a known bug where the IMU pose callback wasn't delivered
  (see Viture's SDK release notes). Make sure you're on SDK **2.3.2 or later**.
- Confirm the device type printed at startup is Gen2 (the Pro). If it's Carina, this
  feeder won't populate pose — Carina uses a different polling API.

## Project layout

```
viture-pro-opentrack/
├── Cargo.toml
├── README.md
├── src/
│   ├── main.rs          # lifecycle + UDP send loop
│   ├── viture_sdk.rs    # runtime FFI bindings to glasses.dll (libloading)
│   └── device.rs        # HID discovery via hidapi (VID 0x35CA)
└── sdk/                 # reference copies from the official SDK
    ├── dll/             # glasses.dll + deps (must be copied next to the exe)
    └── include/         # viture_*.h headers (reference only, not used at build time)
```

## Limitations / future work

- **3DOF only.** No positional translation — the Viture Pro has no SLAM cameras. (The
  SDK *does* expose a 6DOF `gl_pose_carina` polling API for Carina models like Luma/Beast;
  adding it would be a separate path and is not implemented here.)
- **Carina devices not fully supported.** The feeder guards against them with a warning;
  full Carina support would require the DOF-selection + camera-callback registration
  path shown in the official demo.
- **Windows-only.** The SDK ships platform-specific binaries; the FFI and
  `SetDllDirectoryW` logic are Windows-specific.
- **Closed-source dependency.** Unlike the Nreal feeder (pure open-source Rust), this
  depends on Viture's proprietary `glasses.dll`. That's unavoidable — the SDK owns the
  device handle and the IMU fusion.

## License

MIT. Depends on the proprietary Viture XR Glasses SDK (see Viture's terms).

## Acknowledgements

- **Viture Inc.** — the official XR Glasses SDK whose `glasses.dll` and headers this
  drives. The lifecycle sequence and NWU sign mapping are transcribed from the SDK's
  demo (`main.cpp`, `device_enum.cpp`).
- [Opentrack](https://github.com/opentrack/opentrack) — the head-tracking ecosystem this
  feeds into.
