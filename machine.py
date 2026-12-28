"""
Machine abstraction layer and desktop simulation backend for OpenEdgeTrace.

This module defines the `MachineInterface` base class that all hardware
adapters (e.g., LinuxCNC, FluidNC, GRBL) must implement, along with a
`SimulatedMachine` class for hardware-free testing.
"""

import numpy as np
import cv2


class MachineInterface:
    """Abstract base class for CNC machine communication and camera input."""

    def get_position(self) -> tuple[float, float]:
        """Return the current machine X and Y coordinates in millimeters."""
        raise NotImplementedError

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        """Command continuous velocity jogging in mm/s along X and Y axes."""
        raise NotImplementedError

    def stop(self) -> None:
        """Immediately halt all machine movement."""
        raise NotImplementedError

    def get_camera_frame(self) -> np.ndarray:
        """Capture and return the current camera frame as a BGR NumPy array."""
        raise NotImplementedError

    def close(self) -> None:
        """Release any hardware or camera resources cleanly."""
        self.stop()


class SimulatedMachine(MachineInterface):
    """
    Simulates a 2-axis CNC machine with a downward-facing camera moving over
    a high-resolution synthetic template including a calibration dot.
    """

    def __init__(self) -> None:
        """Initialize the virtual workpiece, camera parameters, and start pose."""
        self.px_per_mm: float = 20.0
        self.cam_w: int = 480
        self.cam_h: int = 360
        self.camera_angle_deg: float = 15.0  # Simulated mounting rotation

        # Create a 200x200 mm virtual workspace (4000x4000 px at 20 px/mm)
        self.world_size: int = 4000
        self.world: np.ndarray = (
            np.ones((self.world_size, self.world_size, 3), dtype=np.uint8) * 245
        )

        # Draw a closed polygon template with straight segments and angles
        pts = np.array(
            [
                (1200, 1200),
                (2200, 1150),
                (2600, 1500),
                (2400, 2200),
                (1800, 2000),
                (1300, 2400),
                (1050, 1800),
            ],
            dtype=np.int32,
        )
        cv2.fillPoly(self.world, [pts], (30, 30, 30))

        # Draw a 1.5 mm diameter calibration dot at (45.0 mm, 45.0 mm) -> (900, 900 px)
        cv2.circle(self.world, (900, 900), radius=15, color=(20, 20, 20), thickness=-1)

        # Add subtle sensor noise for realistic thresholding behavior
        noise = np.random.normal(0, 4, self.world.shape).astype(np.int16)
        self.world = np.clip(
            self.world.astype(np.int16) + noise, 0, 255
        ).astype(np.uint8)

        # Position the camera directly over the top edge of the polygon
        self.x_mm: float = 80.0
        self.y_mm: float = 58.8
        self.vx: float = 0.0
        self.vy: float = 0.0

    def move_near_calibration_dot(self) -> None:
        """Jog simulator near the reference dot (slightly off-center for testing)."""
        self.stop()
        self.x_mm = 46.2
        self.y_mm = 44.1

    def get_position(self) -> tuple[float, float]:
        """Return the simulated machine X/Y position in millimeters."""
        return self.x_mm, self.y_mm

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        """Set the current target velocity in mm/s."""
        self.vx = vx_mm_s
        self.vy = vy_mm_s

    def stop(self) -> None:
        """Stop simulated axis motion."""
        self.vx = 0.0
        self.vy = 0.0

    def step_physics(self, dt: float) -> None:
        """Integrate machine position over time step `dt` (in seconds)."""
        self.x_mm += self.vx * dt
        self.y_mm += self.vy * dt

    def get_camera_frame(self) -> np.ndarray:
        """
        Extract a rotated viewport from the virtual workspace centered at the
        current machine coordinates.
        """
        cx = self.x_mm * self.px_per_mm
        cy = self.y_mm * self.px_per_mm

        rot_mat = cv2.getRotationMatrix2D((cx, cy), self.camera_angle_deg, 1.0)
        rot_mat[0, 2] += (self.cam_w / 2.0) - cx
        rot_mat[1, 2] += (self.cam_h / 2.0) - cy

        return cv2.warpAffine(
            self.world,
            rot_mat,
            (self.cam_w, self.cam_h),
            borderMode=cv2.BORDER_CONSTANT,
            borderValue=(200, 200, 200),
        )

