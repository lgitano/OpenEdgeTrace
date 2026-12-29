# OpenEdgeTrace

[![License: GPL v3](https://shields.io)](https://gnu.org)
[![Python 3.10+](https://shields.io)](https://python.org)
[![PySide6](https://shields.io)](https://qt.io)
[![OpenCV](https://shields.io)](https://opencv.org)

An open-source, cross-platform **optical template scanner and closed-loop edge follower** for CNC routers, plasma cutters, and laser engravers. Mount a downward-facing USB microscope or webcam to your toolhead, automatically calibrate scale and rotation on a reference dot, trace physical templates in real time, and export clean **DXF** or **SVG** vectors.

![OpenEdgeTrace Screenshot](docs/screenshot_main.png)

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

### v1.0.0 — Core Release (Completed)
- [x] Closed-loop optical edge follower with adaptive corner braking
- [x] Two-axis dot calibration with saved configuration files
- [x] Dockable Qt6 workspace with zoomable camera and path viewports
- [x] Support for local and networked motion controllers (LinuxCNC, GRBL, Marlin, Klipper, UDP bridge)
- [x] Standalone DXF and 1:1 millimeter SVG export plus embeddable host widget
- [x] Real-time closed-loop edge tracking with adaptive corner deceleration
- [x] Automatic 2-axis dot calibration with persistent `calibration.json`
- [x] Freely dockable & zoomable workspace (`QDockWidget` + `QGraphicsView`)
- [x] Native LinuxCNC 2.9 / 2.10 NML backend & Remote TCP (`linuxcncrsh` port `5007`)
- [x] GRBL 1.1+ / FluidNC / grblHAL backend over USB Serial and TCP/Ethernet
- [x] Marlin (Serial), Klipper (Moonraker HTTP), and UDP Bridge (`Mach3` / `Mach4` / `UCCNC`)
- [x] Zero-dependency R12 DXF and 1:1 millimeter-scaled SVG export
- [x] Embeddable `EdgeTraceWidget` plugin for OpenBurn ([https://github.com](https://github.com/lgitano/OpenBurn))

### v1.1.0 — High-Precision Tracking
- [x] **Dual-Ball Look-Ahead Overlay**: Separate inner centering ring and outer look-ahead target marker for clearer visual feedback and predictive curve steering
- [x] **True-Edge Coordinate Correction**: Compensate residual pixel offset between the crosshair and the detected boundary during high-speed cornering
- [x] **Configurable Export Simplification**: Adjustable tolerance slider plus optional Bezier/spline curve fitting for exported vectors

### v1.2.0 — Sub-Pixel & Host Integration
- [ ] **Sub-Pixel Edge Interpolation**: Measure grayscale gradient transitions across the inner tracking zone to achieve sub-pixel boundary accuracy
- [ ] **Lens Distortion Calibration**: Optional chessboard calibration profile for wide-angle USB microscopes
- [ ] **Native QtVCP / QtDragon Tab**: Direct panel integration inside LinuxCNC screen layouts
- [ ] **cad_fit.py**: Interactive CAD Reconstruction Dialog with Live Preview)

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
| **Linux (x86_64)** | `.AppImage` | Ubuntu 22.04 / Debian 12+ (`GLIBC 2.35+`) | Single-file executable (`chmod +x` and run) |
| **Linux (Universal)** | `.deb` (`all`) | Debian 12/13, Ubuntu 22.04+, Raspberry Pi OS (`amd64`, `arm64`, `armhf`) | Uses system Python; supports native LinuxCNC NML |
| **Windows (x64)** | `.zip` (`.exe`) | Windows 10 / Windows 11 (64-bit) | Standalone single-file executable |
| **macOS (Intel)** | `.dmg` (`x86_64`) | macOS 12 Monterey or newer | Right-click -> *Open* on first launch (unsigned) |
| **macOS (Apple Silicon)** | `.dmg` (`arm64`) | macOS 12 Monterey or newer | Right-click -> *Open* on first launch (unsigned) |

*(Note: Users on older Intel Macs such as macOS 10.14 Mojave can run OpenEdgeTrace directly from source using Python 3.9/3.10 with `PySide6==6.3.2` and `opencv-python==4.6.0.66`.)*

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

