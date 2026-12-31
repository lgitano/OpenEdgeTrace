# Changelog

All notable changes to **OpenEdgeTrace** are documented in this file.

## - 2026-12-31

### Added
- **Full Closed Circle CAD Reconstruction (`cad_fit.py`, `cad_dialog.py`)**: Detects closed circular contours without corners (`CircleSegment`) and exports native R12 DXF `CIRCLE` entities and closed SVG circles.
- **Persistent Export Directory (`export.py`, `ui.py`, `cad_dialog.py`, `qtvcp_panel.py`)**: Remembers the last used export directory across all file dialogs via `QSettings`.

### Improved
- **LinuxCNC QtDragon Embedded Layout (`qtvcp_panel.py`)**: Compact 2-column control strip with aligned action buttons, automatic parent X11 container sizing, `Hide Camera View` toggle for full-width tracking canvas, and persistent dock state restoration.

## - 2026-12-29

### Added
- **Dual-Ball Look-Ahead Overlay (`tracker.py`, `widgets.py`, `plugin_widget.py`)**: Inner green edge-lock indicator paired with outer blue look-ahead target marker for predictive curve steering.
- **True-Edge Coordinate Correction (`ui.py`, `plugin_widget.py`)**: Compensates residual pixel offset between the optical crosshair and the true detected edge during fast cornering.
- **Corner-Preserving Denoising & Configurable Export (`export.py`, `ui.py`)**: Adjustable Ramer-Douglas-Peucker simplification tolerance (`0.01–1.00 mm`) and optional corner-preserving cubic Bezier curve fitting for SVG exports.

## - 2026-12-28

### Added
- **Multi-Backend Control Architecture**:
  - Abstract `MachineInterface` decoupling vision and UI from motion controllers.
  - Native **LinuxCNC 2.9 / 2.10** backend (`machine_linuxcnc.py`) using `linuxcnc.stat` and `linuxcnc.command` with automatic `linuxcnc.nml` resolution.
  - **GRBL 1.1+ / FluidNC** backend (`machine_grbl.py`) supporting USB Serial (`/dev/ttyACM*`, `/dev/ttyUSB*` with CDC `DTR` handling) and raw TCP/Ethernet sockets (`tcp://host:port`).
  - Desktop **Physics Simulator** (`SimulatedMachine`) with configurable camera mounting rotation and built-in calibration dot.
- **Vision & Adaptive Edge-Following (`tracker.py`)**:
  - Selectable color channels (`Gray`, `Red`, `Green`, `Blue`), Gaussian smoothing, binary thresholding, and adjustable look-ahead radius.
  - Combined tangential look-ahead vector with radial edge-centering, adaptive sharp-corner deceleration, and automatic edge recovery.
- **Automatic Camera Calibration (`calibration.py`)**:
  - Non-blocking two-axis dot calibration computing `mm/pixel` scale and mounting angle automatically.
  - Persistent storage in `calibration.json` across restarts.
- **CAD & Vector Export (`export.py`)**:
  - Zero-dependency **R12 ASCII DXF** (`POLYLINE`) and 1:1 millimeter-scaled **SVG** export with Ramer-Douglas-Peucker simplification and automatic loop closure.
- **PySide6 Split-Screen User Interface (`ui.py`, `widgets.py`)**:
  - Resizable side-by-side live camera viewport and real-time 2D toolpath plot.
  - Synchronized slider + spinbox parameter controls, hold-to-jog directional cross (`JogPadWidget`), closed-loop auto-stop, and automatic V4L2 camera discovery (`camera_utils.py`).

## - 2026-12-29

### Added
- **Freely Dockable & Zoomable Workspace (`ui.py`, `widgets.py`)**:
  - Three independent `QDockWidget` panels (**Controls**, **Camera View**, **Tracking Result**) supporting arbitrary horizontal, vertical, tabbed, or floating arrangements with persistent `QSettings` layout restoration.
  - Hardware-accelerated `QGraphicsView` camera and 2D vector path viewports with mouse-wheel zoom, drag panning, and double-click fit-to-view.
  - Hold-to-jog 2D navigation cross (`JogPadWidget`) working across all machine backends.
  - Unsaved contour confirmation prompt on application exit.
- **Expanded Multi-Controller & Network Backends**:
  - Native **LinuxCNC 2.9 / 2.10** local NML backend (`machine_linuxcnc.py`) with automatic `linuxcnc.nml` resolution.
  - **LinuxCNC Remote TCP** backend (`machine_linuxcnc_net.py`) via `linuxcncrsh` (default port `5007`).
  - **GRBL 1.1+ / FluidNC / grblHAL** backend (`machine_grbl.py`) over USB Serial and raw TCP sockets (`tcp://host:port`).
  - **Marlin** USB Serial adapter (`machine_network.py`) using relative `G91 G1`, `M114` polling, and `M410` quickstop.
  - **Klipper** HTTP/REST adapter (`machine_network.py`) via Moonraker (`http://host:7125`).
  - **Universal UDP Bridge** (`machine_network.py` + `bridges/mach4_bridge.lua` & `bridges/uccnc_bridge.cs`) for **Mach3**, **Mach4**, and **UCCNC**.
  - Built-in **Physics Simulator** (`machine.py`).
- **Vision, Calibration & Export (`tracker.py`, `calibration.py`, `export.py`, `plugin_widget.py`)**:
  - Adaptive closed-loop edge following with radial centering, sharp-corner deceleration, and automatic edge recovery.
  - Automatic 2-axis dot calibration with persistent `calibration.json` storage.
  - Zero-dependency **R12 ASCII DXF** and 1:1 millimeter-scaled **SVG** export.
  - Embeddable `EdgeTraceWidget` (`plugin_widget.py`) for host CAM/laser suites such as **OpenBurn**.

