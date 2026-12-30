# OpenEdgeTrace

[![License: GPL v3](https://shields.io)](https://gnu.org)
[![Python 3.10+](https://shields.io)](https://python.org)
[![PySide6](https://shields.io)](https://qt.io)
[![OpenCV](https://shields.io)](https://opencv.org)

An open-source, cross-platform **optical template scanner and closed-loop edge follower** for CNC routers, plasma cutters, and laser engravers. Mount a downward-facing USB microscope or webcam to your toolhead, automatically calibrate scale and rotation on a reference dot, trace physical templates in real time, and export clean **DXF** or **SVG** vectors.

<img width="1920" height="1200" alt="Screenshot from 2026-12-30 16-02-17" src="https://github.com/user-attachments/assets/9a2f4996-ff6a-4463-b6a4-a36c2113ad79" />
<img width="980" height="648" alt="Screenshot from 2026-12-30 16-03-14" src="https://github.com/user-attachments/assets/6b777c3d-5c37-477d-88b6-539e2df8f859" />

## Key Features

- **Multi-Backend Hardware Architecture (`MachineInterface`)**:
  - **LinuxCNC 2.9 / 2.10**: Native Python NML integration (`linuxcnc.stat` & `linuxcnc.command`) with automatic `linuxcnc.nml` discovery—no external C++ server binaries required.
  - **GRBL 1.1+ / FluidNC / grblHAL**: Supports both USB Serial (`/dev/ttyACM*`, `/dev/ttyUSB*`, `COM*`) and Ethernet/TCP sockets (`tcp://host:port`) with low-latency real-time jogging (`$J=G91` + `0x85`).
  - **Built-in Physics Simulator**: Test vision thresholds, auto-calibration, and control loops on the desktop without connected hardware.
- **Automatic 2-Axis Dot Calibration**:
  - Measures exact `mm/pixel` scaling and camera mounting angle (`-180°` to `+180°`) from two known axis test steps over a dark reference dot.
  - Automatically saves and reloads calibration parameters via `calibration.json`.
- **Adaptive Closed-Loop Edge Following**:
  - Combines a directional look-ahead circle, radial edge-centering, adaptive sharp-corner deceleration, and out-of-circle edge recovery.
  - Automatic closed-loop stop once the toolhead returns to the contour start point.
- **Live Split-Screen Qt6 Interface**:
  - Resizable side-by-side camera viewport (*Mask*, *Mixed Overlay*, *Original*) and real-time 2D toolpath preview with synchronized slider/spinbox parameter controls.
- **Zero-Dependency CAD / Vector Export**:
  - Simplifies recorded encoder paths via Ramer-Douglas-Peucker approximation and writes standard **R12 ASCII DXF** polylines and 1:1 millimeter-scaled **SVG** files.

---

## Roadmap

### v1.0.0 — Core Foundation & Multi-Backend Support (Released)
- [x] Adaptive look-ahead edge-following controller with color channel & threshold filtering
- [x] Automatic 4-point visual calibration (`mm/px` scale and camera-to-machine rotation matrix)
- [x] Hardware abstraction for LinuxCNC (Local NML & TCP), GRBL/FluidNC (Serial & TCP), Marlin, Klipper (Moonraker), and Mach3/Mach4/UCCNC (UDP)
- [x] Dockable PySide6 interface with zoomable/pannable camera and live path preview
- [x] 1:1 millimeter DXF (R12) and SVG export with Ramer-Douglas-Peucker simplification

### v1.1.0 — High-Precision Tracking (Released)
- [x] **Dual-Ball Look-Ahead Overlay**: Inner green edge-lock indicator paired with outer blue look-ahead target marker
- [x] **True-Edge Coordinate Correction**: Compensate residual pixel offset between crosshair and detected edge during fast cornering
- [x] **Corner-Preserving Denoise & Configurable Simplification**: Adjustable tolerance slider plus optional cubic Bezier curve fitting for SVG export

### v1.2.0 — CAD Reconstruction & LinuxCNC Integration (Current)
- [x] **Interactive CAD Geometry Reconstruction (`cad_fit.py`, `cad_dialog.py`)**: GIMP-style live before/after preview with uniform arc-length resampling, angle grid snapping (`90°`, `45°`, `15°`), corner intersection stitching, circular arc (`ARC`) fitting, and native R12 DXF `LINE`/`ARC` + SVG `A` export
- [x] **Native LinuxCNC QtVCP / QtDragon Tab (`qtvcp_panel.py`, `qtvcp_embed/`)**: Dockable top-control layout for QtDragon and AXIS (`--xid` X11 embedding) with native NML motion control and camera release toggle
- [x] **Persistent Settings & Hardened GRBL Streaming**: Save/restore backend, port, camera, and slider settings via `QSettings`, store `calibration.json` in `~/.config/OpenEdgeTrace/`, and protect Windows/Linux serial ports with `ok`-flow-control and DTR/RTS reset handling

### v1.3.0 — Extended Firmware & Print-Server Backends
- [ ] **Smoothieware**: Native USB-Serial and Telnet (`:23`) jog & position streaming
- [ ] **RepRapFirmware (Duet 2 / Duet 3)**: HTTP REST (`/rr_status`, `/rr_gcode`) and USB-Serial support
- [ ] **Repetier-Firmware**: Direct USB-Serial G-code motion and position polling
- [ ] **Repetier-Server**: HTTP JSON API (`:3344`) integration with API key support
- [ ] **OctoPrint**: REST API (`:5000`) jog and position bridge (`X-Api-Key`)

### Future / Backlog
- [ ] **Sub-Pixel Edge Interpolation**: Grayscale gradient transition measurement for sub-pixel boundary refinement
- [ ] **Lens Distortion Calibration**: Optional chessboard calibration profile (`lens_profile.json`) for wide-angle overhead cameras
- [ ] **Direct OpenBurn Plugin Integration**: Embed `EdgeTraceWidget` directly into OpenBurn for instant trace-to-laser-layer workflows

---

## Hardware Setup

1. **Camera Mounting**: Rigidly attach a USB microscope or downward-facing webcam to the spindle housing or laser module so the working surface is sharply in focus (recommended field of view: `8 × 6 mm` to `20 × 15 mm`).
2. **Lighting & Contrast**: Ensure even illumination without harsh glare. Use the **Channel** selector (`Gray`, `Red`, `Green`, `Blue`) and **Threshold** slider to achieve a clean black-and-white separation in **Mask (Binarized)** view.
3. **Calibration Reference Dot**: Draw or print a ~`1.0–1.5 mm` matte black dot on white paper placed on the workbed.

![Hardware Mount Example](docs/hardware_setup.jpg)

---
## System Requirements & Prebuilt Releases

Prebuilt binaries for all major desktop platforms are available on the [Releases](https://github.com) page:

| Platform | Package Format | Minimum OS Version | Notes |
| :--- | :--- | :--- | :--- |
| **Linux (x86_64)** | `.AppImage` / `.tar.gz` | Ubuntu 22.04 / Debian 12+ (`GLIBC 2.35+`) | Single-file executable (`chmod +x`) or portable archive |
| **Linux (Universal)** | `.deb` (`all`) | Debian 12/13, Ubuntu 22.04+, Raspberry Pi OS (`amd64`, `arm64`, `armhf`) | Uses system Python; includes native LinuxCNC NML & QtDragon tab |
| **Windows (x64)** | `.zip` (`.exe`) | Windows 10 (1903+) / Windows 11 (64-bit) | Standalone `.exe` (see Windows notes below) |
| **macOS (Intel)** | `.dmg` (`x86_64`) | macOS 12 Monterey or newer | Right-click -> *Open* on first launch (unsigned) |
| **macOS (Apple Silicon)** | `.dmg` (`arm64`) | macOS 12 Monterey or newer | Right-click -> *Open* on first launch (unsigned) |

### Platform Notes
* **Windows 10 / 11 ("N" / Enterprise N Editions):** Windows *N* editions ship without Windows Media Foundation (`MFPlat.DLL`). If OpenCV fails to load, install the official **Media Feature Pack** (*Settings -> Apps -> Optional Features -> Add a feature -> Media Feature Pack*) and the **Microsoft Visual C++ Redistributable (x64)**. For CH340/CP210x laser controllers on Windows 10, install the manufacturer's USB-to-Serial driver if the `COM` port does not appear.
* **Older Intel Macs (e.g., macOS 10.14 Mojave):** Run directly from source using Python 3.9/3.10 with `PySide6==6.3.2` and `opencv-python-headless==4.6.0.66`.

## LinuxCNC Integration (QtDragon / AXIS)

When installed via the `.deb` package (or copied to `/opt/open-edge-trace/`), OpenEdgeTrace embeds directly as a native tab inside LinuxCNC:

### QtDragon (`qtvcp`)
Add these lines to the `[DISPLAY]` section of your machine `.ini` file:
```ini
EMBED_TAB_NAME = Edge Trace
EMBED_TAB_LOCATION = tabWidget_utilities
EMBED_TAB_COMMAND = qtvcp open_edge_trace_tab
```
*(If using a Run-In-Place LinuxCNC build without the `.deb` package, copy `qtvcp_embed/*` into `<your-config-dir>/qtvcp/panels/open_edge_trace_tab/`.)*

### AXIS / Gmoccapy
Add these lines to the `[DISPLAY]` section of your machine `.ini` file:
```ini
EMBED_TAB_NAME = Edge Trace
EMBED_TAB_COMMAND = python3 /opt/open-edge-trace/qtvcp_panel.py --xid {XID}
```

---

## Installation from source

```bash
git clone https://github.com/OpenEdgeTrace.git
cd OpenEdgeTrace

python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt

python3 main.py
```

*(Note for LinuxCNC users: Run `python3 main.py` using the system Python environment where the `linuxcnc` module is installed, or create the venv with `--system-site-packages`.)*

---

## Quick Start Workflow

1. **Connect Backend**: Choose **Simulator**, **LinuxCNC**, or **GRBL** (select serial port or enter `tcp://<ip>:<port>`), select your camera, and click **Apply Backend**.
2. **Calibrate Camera**: Jog the crosshair over the calibration dot using the **Manual Jog** pad and click **Run Auto-Calibration**. Once complete, `calibration.json` is saved automatically.
3. **Position on Edge**: Jog the crosshair onto the boundary of your template and adjust **Threshold** and **Smoothing** until the edge is crisp.
4. **Trace Contour**: Click **Start Edge Following**. Tune **Look-Ahead**, **Feed Rate**, and **Servo Gain** live if needed. With **Auto-Stop at Closed Loop** enabled, tracing stops automatically when returning to the start point.
5. **Export**: Click **Export DXF/SVG...** to save the simplified contour for your CAM or laser software (e.g., SheetCam, FreeCAD, LightBurn, OpenBurn).

---

## Parameter Tuning Guide

| Contour Type | Look-Ahead Radius | Feed Rate | Servo Gain | Notes |
| :--- | :---: | :---: | :---: | :--- |
| **Smooth / Large Shapes** | `65 – 90 px` | `20 – 30 %` | `50 – 70 %` | Fast, ripple-free tracking along gentle curves |
| **90° Corners & Polygons** | `45 – 60 px` | `12 – 18 %` | `40 – 65 %` | Balanced corner deceleration and straight speed |
| **Acute Angles & Fine Detail** | `25 – 35 px` | `8 – 12 %` | `20 – 35 %` | Reaches deep into sharp tips without overshooting |

---

## Project Architecture

```text
OpenEdgeTrace/
|-- main.py                  # Application entry point
|-- ui.py                    # Dockable PySide6 main window & control loop
|-- plugin_widget.py         # Embeddable EdgeTraceWidget for host apps (OpenBurn)
|-- widgets.py               # Zoomable camera/path views, jog pad, slider rows
|-- tracker.py               # OpenCV thresholding, look-ahead circle, corner deceleration
|-- calibration.py           # 2-axis dot calibration state machine & JSON persistence
|-- export.py                # Ramer-Douglas-Peucker simplification + DXF/SVG writers
|-- camera_utils.py          # Cross-platform camera discovery (Linux/Windows/macOS)
|-- machine.py               # Abstract MachineInterface & desktop physics simulator
|-- machine_linuxcnc.py      # Native LinuxCNC 2.9/2.10 NML adapter
|-- machine_linuxcnc_net.py  # Remote LinuxCNC TCP adapter (linuxcncrsh port 5007)
|-- machine_grbl.py          # GRBL 1.1+ / FluidNC USB Serial & TCP/Ethernet adapter
|-- machine_network.py       # Marlin (Serial), Klipper (Moonraker) & UDP Bridge adapters
`-- bridges/                 # Companion UDP scripts for Mach4 (Lua) & UCCNC (C#)

```

---

## License

This project is licensed under the **GNU General Public License v3.0 (GPLv3)** — see the [LICENSE](LICENSE) file for details.

