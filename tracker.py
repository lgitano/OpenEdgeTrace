"""
Computer vision and adaptive dual-ball edge-following controller for OpenEdgeTrace.

Computes:
1. Inner ball (`inner_pt`): closest edge pixel around the optical center for
   high-precision radial centering and true-edge coordinate correction.
2. Outer ball (`outer_pt`): directional look-ahead target on the search circle
   for predictive curve steering and corner deceleration.
"""

import math
import numpy as np
import cv2

class EdgeTracker:
    """Computes dual-ball tracking points and velocity vectors from camera frames."""

    def __init__(self) -> None:
        self.channel: str = "Gray"
        self.smoothing: int = 5
        self.threshold: int = 127
        self.lookahead_r: int = 45
        self.last_dir: np.ndarray = np.array([1.0, 0.0], dtype=float)

    def reset_direction(self) -> None:
        """Reset remembered travel heading before starting a new trace."""
        self.last_dir = np.array([1.0, 0.0], dtype=float)

    def process_frame(self, frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """Extract selected color channel, apply Gaussian blur, and threshold."""
        if self.channel == "Red":
            gray = frame[:, :, 2]
        elif self.channel == "Green":
            gray = frame[:, :, 1]
        elif self.channel == "Blue":
            gray = frame[:, :, 0]
        else:
            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        k = max(1, int(self.smoothing) | 1)
        blurred = cv2.GaussianBlur(gray, (k, k), 0)
        _, mask = cv2.threshold(blurred, self.threshold, 255, cv2.THRESH_BINARY)
        return gray, mask

    def compute_tracking_vector(
        self, mask: np.ndarray
    ) -> tuple[
        float,
        float,
        tuple[int, int] | None,
        tuple[int, int] | None,
        tuple[float, float],
        bool,
    ]:
        """
        Compute normalized velocity command and dual-ball overlay points.

        Returns:
            `(vx_cam, vy_cam, inner_pt, outer_pt, edge_offset_px, found)`
        """
        h, w = mask.shape
        cx, cy = w // 2, h // 2
        center_vec = np.array([float(cx), float(cy)], dtype=float)

        # Detect morphological boundary pixels (white edge pixels touching black)
        kernel = np.ones((3, 3), np.uint8)
        eroded = cv2.erode(mask, kernel, iterations=1)
        edge_img = cv2.subtract(mask, eroded)

        # 1. Inner ball: nearest edge pixel within inner capture zone
        inner_r = max(12, int(self.lookahead_r * 0.45))
        y_min = max(0, cy - inner_r)
        y_max = min(h, cy + inner_r + 1)
        x_min = max(0, cx - inner_r)
        x_max = min(w, cx + inner_r + 1)

        roi = edge_img[y_min:y_max, x_min:x_max]
        ry, rx = np.where(roi > 0)

        inner_pt: tuple[int, int] | None = None
        edge_offset_px = (0.0, 0.0)
        center_pull = np.zeros(2, dtype=float)

        if len(rx) > 0:
            pts_inner = np.column_stack((rx + x_min, ry + y_min)).astype(float)
            dists_inner = np.linalg.norm(pts_inner - center_vec, axis=1)
            nearest_idx = int(np.argmin(dists_inner))
            nearest_pt = pts_inner[nearest_idx]
            inner_pt = (int(round(nearest_pt[0])), int(round(nearest_pt[1])))
            diff_inner = nearest_pt - center_vec
            edge_offset_px = (float(diff_inner[0]), float(diff_inner[1]))

            dist_val = float(dists_inner[nearest_idx])
            if dist_val > 1.0:
                center_pull = (diff_inner / dist_val) * min(1.0, dist_val / float(inner_r))

        # 2. Outer ball: look-ahead intersection on circle of radius `lookahead_r`
        r = max(12, int(self.lookahead_r))
        angles = np.linspace(0, 2.0 * math.pi, 360, endpoint=False)
        xs = np.clip(np.round(cx + r * np.cos(angles)).astype(int), 0, w - 1)
        ys = np.clip(np.round(cy + r * np.sin(angles)).astype(int), 0, h - 1)

        vals = mask[ys, xs]
        transitions = np.where(np.diff(vals.astype(int), append=vals[0]) != 0)[0]

        if len(transitions) == 0:
            if len(rx) > 0:
                # Edge inside inner zone but hasn't reached outer look-ahead circle yet
                norm = float(np.linalg.norm(center_pull))
                if norm > 1e-6:
                    u = center_pull / norm
                    return float(u[0]) * 0.4, float(u[1]) * 0.4, inner_pt, None, edge_offset_px, True
            return 0.0, 0.0, None, None, (0.0, 0.0), False

        best_score = -999.0
        best_vec = np.zeros(2, dtype=float)
        best_outer: tuple[int, int] | None = None

        for idx in transitions:
            tx, ty = int(xs[idx]), int(ys[idx])
            vec = np.array([tx - cx, ty - cy], dtype=float)
            norm = float(np.linalg.norm(vec))
            if norm < 1e-6:
                continue
            unit_vec = vec / norm
            alignment = float(np.dot(unit_vec, self.last_dir))
            if alignment > best_score:
                best_score = alignment
                best_vec = unit_vec
                best_outer = (tx, ty)

        # Predictive corner slowdown based on inner-to-outer angular deflection
        corner_scale = 1.0
        if inner_pt is not None and best_outer is not None:
            v_in_to_out = np.array(
                [best_outer[0] - inner_pt[0], best_outer[1] - inner_pt[1]], dtype=float
            )
            n_io = float(np.linalg.norm(v_in_to_out))
            if n_io > 1e-6:
                dir_io = v_in_to_out / n_io
                turn_cos = float(np.clip(np.dot(dir_io, self.last_dir), -1.0, 1.0))
                corner_scale = max(0.28, 0.5 * (1.0 + turn_cos))

        cmd_vec = best_vec * 0.72 + center_pull * 0.48
        cmd_norm = float(np.linalg.norm(cmd_vec))
        if cmd_norm > 1e-6:
            cmd_vec = (cmd_vec / cmd_norm) * corner_scale

        self.last_dir = 0.75 * self.last_dir + 0.25 * best_vec
        dir_norm = float(np.linalg.norm(self.last_dir))
        if dir_norm > 1e-6:
            self.last_dir /= dir_norm

        return (
            float(cmd_vec[0]),
            float(cmd_vec[1]),
            inner_pt,
            best_outer,
            edge_offset_px,
            True,
        )

