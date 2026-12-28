"""
LinuxCNC and V4L2 USB camera hardware adapter for OpenEdgeTrace.

Uses the native `linuxcnc` Python module (`stat` and `command`) with explicit
Teleop/Manual mode initialization for reliable continuous Cartesian jogging.
"""

import os
import time
import numpy as np
import cv2
from machine import MachineInterface
from camera_utils import open_camera_capture

try:
    import linuxcnc
except ImportError:
    linuxcnc = None

DEFAULT_NML_PATHS = (
    "/usr/share/linuxcnc/linuxcnc.nml",
    "/etc/linuxcnc/linuxcnc.nml",
)

class LinuxCNCMachine(MachineInterface):
    """Hardware backend connecting OpenEdgeTrace to a running LinuxCNC instance."""

    def __init__(self, camera_index: int = 0) -> None:
        """
        Connect to LinuxCNC status/command channels and open the USB camera.

        Args:
            camera_index: V4L2 device index (e.g., 0 for `/dev/video0`).
        """
        if linuxcnc is None:
            raise RuntimeError(
                "Python module 'linuxcnc' not found. Run inside a LinuxCNC environment."
            )

        for nml_path in DEFAULT_NML_PATHS:
            if os.path.exists(nml_path):
                linuxcnc.nmlfile = nml_path
                break

        self.stat = linuxcnc.stat()
        self.cmd = linuxcnc.command()
        self.stat.poll()

        self.camera_index = camera_index
        self.cap: cv2.VideoCapture | None = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = cv2.VideoCapture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            raise RuntimeError(f"Could not open camera /dev/video{camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._last_vx: float = 0.0
        self._last_vy: float = 0.0
        self._last_cmd_time: float = 0.0
        self._teleop_initialized: bool = False

    def get_status_reason(self) -> tuple[bool, str]:
        """Poll LinuxCNC state and return `(is_ready, human_readable_status)`."""
        self.stat.poll()
        if self.stat.estop != 0:
            return False, "LinuxCNC: E-STOP active"
        if self.stat.task_state != linuxcnc.STATE_ON:
            return False, "LinuxCNC: Machine power OFF (F2)"
        if not (self.stat.homed[0] and self.stat.homed[1]):
            return False, "LinuxCNC: X/Y axes not homed"
        return True, "LinuxCNC: Connected & Ready"

    def get_position(self) -> tuple[float, float]:
        """Return current work-coordinate (G54/active) X and Y positions in mm."""
        self.stat.poll()
        pos = self.stat.actual_position
        offset = self.stat.g5x_offset
        return float(pos[0] - offset[0]), float(pos[1] - offset[1])

    def _ensure_manual_teleop(self) -> None:
        """Switch LinuxCNC into MANUAL + TELEOP mode once before jogging."""
        self.stat.poll()
        if self.stat.task_mode != linuxcnc.MODE_MANUAL:
            self.cmd.mode(linuxcnc.MODE_MANUAL)
            self.cmd.wait_complete(1.0)
            self._teleop_initialized = False

        if not self._teleop_initialized:
            self.cmd.teleop_enable(1)
            self.cmd.wait_complete(1.0)
            self._teleop_initialized = True

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        """Command continuous velocity jogging on X (axis 0) and Y (axis 1)."""
        ready, _ = self.get_status_reason()
        if not ready:
            return

        now = time.monotonic()
        if (
            abs(vx_mm_s - self._last_vx) < 0.15
            and abs(vy_mm_s - self._last_vy) < 0.15
            and (now - self._last_cmd_time) < 0.10
        ):
            return

        self._ensure_manual_teleop()

        vx_mm_min = vx_mm_s * 60.0
        vy_mm_min = vy_mm_s * 60.0

        # jjogmode=False -> Cartesian axis jogging in Teleop mode (0=X, 1=Y)
        if abs(vx_mm_min) > 1.0:
            self.cmd.jog(linuxcnc.JOG_CONTINUOUS, False, 0, vx_mm_min)
        elif abs(self._last_vx) > 0.0:
            self.cmd.jog(linuxcnc.JOG_STOP, False, 0)

        if abs(vy_mm_min) > 1.0:
            self.cmd.jog(linuxcnc.JOG_CONTINUOUS, False, 1, vy_mm_min)
        elif abs(self._last_vy) > 0.0:
            self.cmd.jog(linuxcnc.JOG_STOP, False, 1)

        self._last_vx = vx_mm_s if abs(vx_mm_min) > 1.0 else 0.0
        self._last_vy = vy_mm_s if abs(vy_mm_min) > 1.0 else 0.0
        self._last_cmd_time = now

    def stop(self) -> None:
        """Halt continuous jogging on both X and Y axes."""
        if linuxcnc is not None:
            try:
                self.cmd.jog(linuxcnc.JOG_STOP, False, 0)
                self.cmd.jog(linuxcnc.JOG_STOP, False, 1)
            except Exception:
                pass
        self._last_vx = 0.0
        self._last_vy = 0.0
        self._teleop_initialized = False

    def get_camera_frame(self) -> np.ndarray:
        """Read the latest BGR frame from the USB microscope / webcam."""
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        if not ret or frame is None:
            return np.zeros((480, 640, 3), dtype=np.uint8)
        return frame

    def close(self) -> None:
        """Stop axes and release the camera device cleanly."""
        self.stop()
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None

