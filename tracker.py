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
        self._last_blurred = blurred
        _, mask = cv2.threshold(blurred, self.threshold, 255, cv2.THRESH_BINARY)
        return gray, mask

    def _refine_subpixel_edge(
        self, pt: np.ndarray, center: np.ndarray
    ) -> np.ndarray:
        """
        Refine a pixel edge coordinate to sub-pixel precision using parabolic
        gradient centroid interpolation on the blurred grayscale image.
        """
        if self._last_blurred is None:
            return pt

        h, w = self._last_blurred.shape
        vec = pt - center
        norm = float(np.linalg.norm(vec))
        if norm < 1e-6:
            return pt
        normal = vec / norm

        # Sample intensity along normal from -3 px to +3 px around `pt`
        offsets = np.arange(-3, 4, dtype=float)
        sample_xs = pt[0] + offsets * normal[0]
        sample_ys = pt[1] + offsets * normal[1]

        if (
            np.min(sample_xs) < 1
            or np.max(sample_xs) >= w - 2
            or np.min(sample_ys) < 1
            or np.max(sample_ys) >= h - 2
        ):
            return pt

        # Bilinear sampling on blurred grayscale image
        x0 = np.floor(sample_xs).astype(int)
        y0 = np.floor(sample_ys).astype(int)
        fx = sample_xs - x0
        fy = sample_ys - y0

        img = self._last_blurred.astype(float)
        vals = (
            img[y0, x0] * (1.0 - fx) * (1.0 - fy)
            + img[y0, x0 + 1] * fx * (1.0 - fy)
            + img[y0 + 1, x0] * (1.0 - fx) * fy
            + img[y0 + 1, x0 + 1] * fx * fy
        )

        # Gradient magnitude along the 1D normal profile
        grads = np.abs(np.gradient(vals))
        total_g = float(np.sum(grads))
        if total_g < 1e-6:
            return pt

        sub_shift = float(np.sum(offsets * grads) / total_g)
        sub_shift = float(np.clip(sub_shift, -1.5, 1.5))
        return pt + sub_shift * normal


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
        Original v1.1.0 dual-ball look-ahead controller enhanced with sub-pixel
        grayscale gradient edge refinement.
        """
        h, w = mask.shape
        cx, cy = w // 2, h // 2
        center_vec = np.array([float(cx), float(cy)], dtype=float)

        # Morphological boundary pixels
        kernel = np.ones((3, 3), np.uint8)
        eroded = cv2.erode(mask, kernel, iterations=1)
        edge_img = cv2.subtract(mask, eroded)

        # 1. Inner ball: nearest edge pixel within inner capture zone + sub-pixel refinement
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
            refined_pt = self._refine_subpixel_edge(nearest_pt, center_vec)
            inner_pt = (int(round(refined_pt[0])), int(round(refined_pt[1])))
            diff_inner = refined_pt - center_vec
            edge_offset_px = (float(diff_inner[0]), float(diff_inner[1]))

            dist_val = float(np.linalg.norm(diff_inner))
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


