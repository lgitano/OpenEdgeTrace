# Changelog

All notable changes to **OpenEdgeTrace** are documented in this file.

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

