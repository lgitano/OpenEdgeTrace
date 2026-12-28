"""
Computer vision and closed-loop edge-following algorithms for OpenEdgeTrace.

Combines a directional look-ahead circle, radial edge-centering, sharp-corner
agility, aggressive corner deceleration, and out-of-circle edge recovery.
"""

import numpy as np
import cv2

class EdgeTracker:
    """Detects edges in camera frames and computes tracking + centering vectors."""

    def __init__(self) -> None:
        self.smoothing: int = 5
        self.threshold: int = 128
        self.lookahead_r: int = 45
        self.channel: str = "Gray"
        self.last_dir: np.ndarray = np.array([1.0, 0.0])

    def reset_direction(self) -> None:
        """Reset the forward tracking direction vector."""
        self.last_dir = np.array([1.0, 0.0])

    def _extract_channel(self, frame: np.ndarray) -> np.ndarray:
        if self.channel == "Blue":
            return frame[:, :, 0]
        if self.channel == "Green":
            return frame[:, :, 1]
        if self.channel == "Red":
            return frame[:, :, 2]
        return cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    def process_frame(self, frame: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        single = self._extract_channel(frame)
        k = max(1, self.smoothing | 1)
        blurred = cv2.GaussianBlur(single, (k, k), 0)
        _, mask = cv2.threshold(blurred, self.threshold, 255, cv2.THRESH_BINARY)
        return blurred, mask

    def _find_nearest_edge_offset(
        self, mask: np.ndarray, search_radius: int
    ) -> tuple[np.ndarray, float]:
        """
        Find the vector from image center to the closest edge pixel within
        `search_radius`, returning `(normalized_vector, distance_px)`.
        """
        h, w = mask.shape
        cx, cy = w // 2, h // 2
        r = search_radius

        y0, y1 = max(0, cy - r), min(h, cy + r + 1)
        x0, x1 = max(0, cx - r), min(w, cx + r + 1)
        roi = mask[y0:y1, x0:x1]

        kernel = np.ones((3, 3), np.uint8)
        edges = cv2.morphologyEx(roi, cv2.MORPH_GRADIENT, kernel)
        ys, xs = np.where(edges > 0)
        if len(xs) == 0:
            return np.zeros(2, dtype=float), float("inf")

        dx = (xs + x0) - cx
        dy = (ys + y0) - cy
        dists = np.hypot(dx, dy)
        min_idx = int(np.argmin(dists))
        dist = float(dists[min_idx])
        if dist < 1e-5:
            return np.zeros(2, dtype=float), 0.0

        vec = np.array([dx[min_idx], dy[min_idx]], dtype=float) / dist
        return vec, dist

    def compute_tracking_vector(
        self, mask: np.ndarray
    ) -> tuple[float, float, tuple[int, int] | None, bool]:
        """
        Compute a combined forward + edge-centering vector with sharp-corner
        agility and aggressive corner deceleration.
        """
        h, w = mask.shape
        cx, cy = w // 2, h // 2
        r = self.lookahead_r

        angles = np.linspace(0, 2 * np.pi, 360, endpoint=False)
        xs = np.round(cx + r * np.cos(angles)).astype(int)
        ys = np.round(cy + r * np.sin(angles)).astype(int)

        valid = (xs >= 0) & (xs < w) & (ys >= 0) & (ys < h)
        vals = np.zeros_like(angles)
        vals[valid] = mask[ys[valid], xs[valid]]

        diffs = np.diff(vals, append=vals[0])
        edge_indices = np.where(np.abs(diffs) > 128)[0]

        best_score = -999.0
        best_pt: tuple[int, int] | None = None
        best_vec: np.ndarray | None = None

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

        if best_pt is None or best_vec is None or best_score < -0.65:
            rec_vec, rec_dist = self._find_nearest_edge_offset(mask, search_radius=r * 2)
            if rec_dist < r * 2:
                rx = int(round(cx + rec_vec[0] * min(rec_dist, float(r))))
                ry = int(round(cy + rec_vec[1] * min(rec_dist, float(r))))
                return float(rec_vec[0] * 0.35), float(rec_vec[1] * 0.35), (rx, ry), True
            return 0.0, 0.0, None, False

        alignment = float(np.clip(np.dot(best_vec, self.last_dir), -1.0, 1.0))

        # React immediately on sharp corners, smooth gently on straight lines
        alpha = 0.85 if alignment < 0.85 else 0.25
        self.last_dir = (1.0 - alpha) * self.last_dir + alpha * best_vec
        self.last_dir /= np.linalg.norm(self.last_dir)

        center_dir, center_dist = self._find_nearest_edge_offset(mask, search_radius=r)
        pull_weight = min(0.55, (center_dist / max(1.0, float(r))) * 0.75)
        combined = best_vec + pull_weight * center_dir
        c_norm = np.linalg.norm(combined)
        if c_norm > 1e-5:
            combined /= c_norm

        # Aggressive deceleration in sharp corners so the axis doesn't overshoot
        clamped_align = max(0.0, alignment)
        speed_scale = 0.15 + 0.85 * (clamped_align ** 3)

        return (
            float(combined[0] * speed_scale),
            float(combined[1] * speed_scale),
            best_pt,
            True,
        )

