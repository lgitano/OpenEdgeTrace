# OpenScanCNC

An open-source optical template scanner and edge-following tool for CNC machines, inspired by SheetCam's *Scanything*. Built with **Python**, **PySide6 (Qt6)**, and **OpenCV**.

## Features (v0.1.0 - Prototype)
- **Modular Machine Backend (`MachineInterface`)**: Decoupled architecture ready for LinuxCNC, FluidNC/GRBL, or desktop simulation.
- **Real-Time Edge Tracking (`EdgeTracker`)**: Uses Gaussian smoothing, binary thresholding, and a directional look-ahead circle to follow contours continuously.
- **Desktop Simulation (`SimulatedMachine`)**: Virtual workpiece with adjustable camera rotation and noise to test control loops without hardware.
- **Live Qt6 Interface (`MainWindow`)**: Real-time tuning of smoothing, threshold, feed rate, and servo gain with Original, Mask, and Mixed overlay views.

## Installation

```bash
git clone https://github.com<your-username>/openscancnc.git
cd openscancnc
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

## Usage

```bash
python3 main.py
```

## Roadmap
- [ ] Automatic 2-axis dot calibration (scale & camera rotation matrix)
- [ ] DXF / SVG contour export (`ezdxf` + Ramer-Douglas-Peucker simplification)
- [ ] Native LinuxCNC 2.9 / 2.10 adapter (`linuxcnc` Python module)
- [ ] FluidNC / GRBL serial & WebSocket adapter

