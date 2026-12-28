"""
Computer vision and edge-following algorithms for OpenScanCNC.

Processes raw camera frames into binary masks and computes directional
look-ahead vectors along high-contrast boundaries.
"""

import numpy as np
import cv2


class EdgeTracker:
    """Detects edges in camera frames and computes tracking vectors."""

    def __init__(self) -> None:
        """Initialize image processing and look-ahead parameters."""
        self.smoothing: int = 5       # Gaussian blur kernel size (odd integer)
        self.threshold: int = 128     # Binary threshold level (0..255)
        self.lookahead_r: int = 45    # Radius of the look-ahead circle in px
        self.last_dir: np.ndarray = np.array([1.0, 0.0])

    def reset_direction(self) -> None:
        """Reset the forward tracking direction vector to +X in camera space."""
        self.last_dir = np.array([1.0, 0.0])

    def process_frame(self, frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """
        Convert a BGR frame to grayscale, apply Gaussian smoothing, and
        binarize it into a pure black-and-white mask.

        Args:
            frame: Input BGR image from the camera.

        Returns:
            A tuple of `(blurred_gray, binary_mask)`.
        """
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
        k = max(1, self.smoothing | 1)  # Ensure kernel size is odd
        blurred = cv2.GaussianBlur(gray, (k, k), 0)
        _, mask = cv2.threshold(blurred, self.threshold, 255, cv2.THRESH_BINARY)
        return blurred, mask

    def compute_tracking_vector(
        self, mask: np.ndarray
    ) -> tuple[float, float, tuple[int, int] | None, bool]:
        """
        Sample a circle around the image center to locate the edge crossing
        most aligned with the current travel direction.

        Args:
            mask: Binarized single-channel image (values 0 or 255).

        Returns:
            `(vx_cam, vy_cam, target_pt, edge_found)` where `(vx_cam, vy_cam)`
            is a unit direction vector in camera pixel coordinates.
        """
        h, w = mask.shape
        cx, cy = w // 2, h // 2
        r = self.lookahead_r

        # Sample 360 points around the look-ahead circle
        angles = np.linspace(0, 2 * np.pi, 360, endpoint=False)
        xs = np.round(cx + r * np.cos(angles)).astype(int)
        ys = np.round(cy + r * np.sin(angles)).astype(int)

        valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
        vals = np.zeros_like(angles)
        vals[valid] = mask[ys[valid], xs[valid]]

        # Detect black-to-white or white-to-black transitions along the perimeter
        diffs = np.diff(vals, append=vals[0])
        edge_indices = np.where(np.abs(diffs) > 128)[0]

        if len(edge_indices) == 0:
            return 0.0, 0.0, None, False

        best_score = -999.0
        best_pt: tuple[int, int] | None = None
        best_vec: np.ndarray | None = None

        # Pick the edge crossing that best continues the previous direction
        for idx in edge_indices:
            px, py = int(xs[idx]), int(ys[idx])
            vec = np.array([px - cx, py - cy], dtype=float)
            norm = np.linalg.norm(vec)
            if norm < 1e-5:
                continue
            unit_vec = vec / norm
            score = float(np.dot(unit_vec, self.last_dir))
            if score > best_score:
                best_score = score
                best_pt = (px, py)
                best_vec = unit_vec

        # Reject sudden reversals (> 120 degrees) to avoid backtracking
        if best_pt is None or best_vec is None or best_score < -0.5:
            return 0.0, 0.0, None, False

        # Exponentially smooth the travel direction vector
        self.last_dir = 0.7 * self.last_dir + 0.3 * best_vec
        self.last_dir /= np.linalg.norm(self.last_dir)

        return float(best_vec[0]), float(best_vec[1]), best_pt, True

