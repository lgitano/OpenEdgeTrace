"""
Automatic two-axis camera calibration for OpenEdgeTrace with JSON persistence.

Detects a dark circular calibration dot in the binarized camera mask, steps
the machine by a known +X and +Y displacement from its current pose, computes
the 2x2 affine mapping from camera pixel vectors to machine coordinates, and
persists the result to `calibration.json`.
"""

import os
import json
from enum import Enum, auto
import math
import numpy as np
import cv2

_CONFIG_DIR = os.path.join(os.path.expanduser("~"), ".config", "OpenEdgeTrace")
os.makedirs(_CONFIG_DIR, exist_ok=True)
DEFAULT_CALIB_FILE = os.path.join(_CONFIG_DIR, "calibration.json")

class CalibState(Enum):
    """States of the non-blocking automatic calibration sequence."""

    IDLE = auto()
    RECORD_P0 = auto()
    MOVE_X = auto()
    SETTLE_X = auto()
    MOVE_Y = auto()
    SETTLE_Y = auto()
    DONE = auto()
    FAILED = auto()

class CameraCalibrator:
    """Computes and persists scale and camera mounting angle using a reference dot."""

    def __init__(self, calib_file: str = DEFAULT_CALIB_FILE) -> None:
        self.calib_file: str = calib_file
        self.state: CalibState = CalibState.IDLE
        self.status_msg: str = "Not calibrated"
        self.step_mm: float = 2.0
        self.cam_to_machine: np.ndarray = np.eye(2, dtype=float)
        self.mm_per_px: float = 0.05
        self.angle_deg: float = 0.0

        self._p0_px: np.ndarray | None = None
        self._p0_mach: tuple[float, float] = (0.0, 0.0)
        self._px_after_x: np.ndarray | None = None
        self._mach_after_x: tuple[float, float] = (0.0, 0.0)
        self._target_mach: tuple[float, float] = (0.0, 0.0)
        self._settle_ticks: int = 0

        self.load_from_disk()

    def save_to_disk(self) -> None:
        """Save the current calibration matrix, scale, and angle to JSON."""
        data = {
            "mm_per_px": float(self.mm_per_px),
            "angle_deg": float(self.angle_deg),
            "cam_to_machine": self.cam_to_machine.tolist(),
        }
        try:
            with open(self.calib_file, "w", encoding="utf-8") as f:
                json.dump(data, f, indent=2)
        except Exception:
            pass

    def load_from_disk(self) -> bool:
        """Load previously saved calibration parameters if `calibration.json` exists."""
        if not os.path.exists(self.calib_file):
            return False
        try:
            with open(self.calib_file, "r", encoding="utf-8") as f:
                data = json.load(f)
            mat = np.array(data["cam_to_machine"], dtype=float)
            if mat.shape != (2, 2):
                return False
            self.cam_to_machine = mat
            self.mm_per_px = float(data["mm_per_px"])
            self.angle_deg = float(data["angle_deg"])
            self.state = CalibState.DONE
            self.status_msg = (
                f"Loaded: {self.mm_per_px:.4f} mm/px | Angle: {self.angle_deg:.1f}°"
            )
            return True
        except Exception:
            return False

    def start(self, step_mm: float = 2.0) -> None:
        """Begin calibration immediately from the current dot position."""
        self.step_mm = step_mm
        self.state = CalibState.RECORD_P0
        self.status_msg = "Locking initial dot..."
        self._settle_ticks = 6

    def cancel(self) -> None:
        """Abort an ongoing calibration sequence without erasing a valid result."""
        if self.state not in (CalibState.IDLE, CalibState.DONE):
            self.state = CalibState.IDLE
            self.status_msg = "Calibration cancelled"

    @staticmethod
    def find_dot_centroid(mask: np.ndarray) -> tuple[float, float] | None:
        """Locate the dark calibration dot nearest to the image center."""
        inv = cv2.bitwise_not(mask)
        num_labels, _, stats, centroids = cv2.connectedComponentsWithStats(inv)

        h, w = mask.shape
        img_center = np.array([w / 2.0, h / 2.0])
        best_centroid: tuple[float, float] | None = None
        best_dist = float("inf")

        for label_idx in range(1, num_labels):
            area = stats[label_idx, cv2.CC_STAT_AREA]
            box_w = stats[label_idx, cv2.CC_STAT_WIDTH]
            box_h = stats[label_idx, cv2.CC_STAT_HEIGHT]

            if area < 20 or area > (w * h * 0.25):
                continue
            aspect = box_w / max(1.0, float(box_h))
            if not (0.45 <= aspect <= 2.2):
                continue

            c = centroids[label_idx]
            dist = float(np.linalg.norm(c - img_center))
            if dist < best_dist:
                best_dist = dist
                best_centroid = (float(c[0]), float(c[1]))

        return best_centroid

    def step(
        self, mask: np.ndarray, mach_pos: tuple[float, float]
    ) -> tuple[float, float, tuple[float, float] | None]:
        """Advance the calibration state machine by one frame."""
        if self.state in (CalibState.DONE, CalibState.FAILED):
            return 0.0, 0.0, None

        dot = self.find_dot_centroid(mask)
        if self.state == CalibState.IDLE:
            return 0.0, 0.0, dot

        if dot is None:
            self.state = CalibState.FAILED
            self.status_msg = "Error: Dot lost! Use smaller step or center dot."
            return 0.0, 0.0, None

        if self.state == CalibState.RECORD_P0:
            self._settle_ticks -= 1
            if self._settle_ticks <= 0:
                self._p0_px = np.array(dot)
                self._p0_mach = mach_pos
                self._target_mach = (mach_pos[0] + self.step_mm, mach_pos[1])
                self.state = CalibState.MOVE_X
                self.status_msg = f"Stepping +{self.step_mm:.1f} mm X..."
            return 0.0, 0.0, dot

        if self.state == CalibState.MOVE_X:
            dx = self._target_mach[0] - mach_pos[0]
            if abs(dx) < 0.05:
                self.state = CalibState.SETTLE_X
                self._settle_ticks = 10
                return 0.0, 0.0, dot
            return float(np.clip(dx * 3.0, -4.0, 4.0)), 0.0, dot

        if self.state == CalibState.SETTLE_X:
            self._settle_ticks -= 1
            if self._settle_ticks <= 0:
                self._px_after_x = np.array(dot)
                self._mach_after_x = mach_pos
                self._target_mach = (mach_pos[0], mach_pos[1] + self.step_mm)
                self.state = CalibState.MOVE_Y
                self.status_msg = f"Stepping +{self.step_mm:.1f} mm Y..."
            return 0.0, 0.0, dot

        if self.state == CalibState.MOVE_Y:
            dy = self._target_mach[1] - mach_pos[1]
            if abs(dy) < 0.05:
                self.state = CalibState.SETTLE_Y
                self._settle_ticks = 10
                return 0.0, 0.0, dot
            return 0.0, float(np.clip(dy * 3.0, -4.0, 4.0)), dot

        if self.state == CalibState.SETTLE_Y:
            self._settle_ticks -= 1
            if self._settle_ticks <= 0:
                self._solve_transform(np.array(dot), mach_pos)
            return 0.0, 0.0, dot

        return 0.0, 0.0, dot

    def _solve_transform(
        self, px_after_y: np.ndarray, mach_after_y: tuple[float, float]
    ) -> None:
        """Compute and persist the 2x2 camera-to-machine matrix."""
        assert self._p0_px is not None and self._px_after_x is not None

        d_px_1 = self._p0_px - self._px_after_x
        d_px_2 = self._px_after_x - px_after_y

        d_m_1 = np.array(
            [
                self._mach_after_x[0] - self._p0_mach[0],
                self._mach_after_x[1] - self._p0_mach[1],
            ]
        )
        d_m_2 = np.array(
            [
                mach_after_y[0] - self._mach_after_x[0],
                mach_after_y[1] - self._mach_after_x[1],
            ]
        )

        px_mat = np.column_stack((d_px_1, d_px_2))
        mach_mat = np.column_stack((d_m_1, d_m_2))

        if abs(np.linalg.det(px_mat)) < 1e-3:
            self.state = CalibState.FAILED
            self.status_msg = "Error: Degenerate calibration movement"
            return

        jacobian = mach_mat @ np.linalg.inv(px_mat)
        scale_x = float(np.linalg.norm(jacobian[:, 0]))
        scale_y = float(np.linalg.norm(jacobian[:, 1]))
        self.mm_per_px = 0.5 * (scale_x + scale_y)

        self.cam_to_machine = jacobian / self.mm_per_px
        self.angle_deg = math.degrees(
            math.atan2(self.cam_to_machine[1, 0], self.cam_to_machine[0, 0])
        )
        self.state = CalibState.DONE
        self.status_msg = (
            f"Calibrated: {self.mm_per_px:.4f} mm/px | Angle: {self.angle_deg:.1f}°"
        )
        self.save_to_disk()

