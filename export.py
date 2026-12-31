"""
Zero-dependency R12 ASCII DXF and 1:1 millimeter SVG vector export for OpenEdgeTrace.

Includes Ramer-Douglas-Peucker polyline simplification and optional Catmull-Rom
to Cubic Bezier curve fitting for smooth CAD/CAM vectors.
"""

import os
import math
import numpy as np


def _rdp_recursive(pts: np.ndarray, epsilon: float) -> np.ndarray:
    """Simplify a 2D polyline using the Ramer-Douglas-Peucker algorithm."""
    if len(pts) < 3:
        return pts

    start, end = pts[0], pts[-1]
    line_vec = end - start
    line_len = float(np.linalg.norm(line_vec))

    if line_len < 1e-9:
        dists = np.linalg.norm(pts - start, axis=1)
    else:
        cross = np.abs(
            line_vec[0] * (start[1] - pts[:, 1]) - (start[0] - pts[:, 0]) * line_vec[1]
        )
        dists = cross / line_len

    max_idx = int(np.argmax(dists))
    max_dist = float(dists[max_idx])

    if max_dist > epsilon:
        left = _rdp_recursive(pts[: max_idx + 1], epsilon)
        right = _rdp_recursive(pts[max_idx:], epsilon)
        return np.vstack((left[:-1], right))

    return np.vstack((start, end))

def _smooth_preserve_corners(pts: np.ndarray, is_closed: bool, window: int = 5) -> np.ndarray:
    """Smooth high-frequency pixel jitter along straight/curved runs while keeping corners sharp."""
    n = len(pts)
    if n < 5:
        return pts

    out = pts.copy()
    half = window // 2
    for i in range(n):
        if not is_closed and (i < half or i >= n - half):
            continue

        p_prev = pts[(i - 2) % n]
        p_curr = pts[i]
        p_next = pts[(i + 2) % n]

        v1 = p_curr - p_prev
        v2 = p_next - p_curr
        n1 = float(np.linalg.norm(v1))
        n2 = float(np.linalg.norm(v2))
        if n1 > 1e-6 and n2 > 1e-6:
            cos_a = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
            # Do not smooth across corners sharper than ~35 degrees
            if cos_a < math.cos(math.radians(35.0)):
                continue

        idxs = [(i + k) % n for k in range(-half, half + 1)]
        out[i] = np.mean(pts[idxs], axis=0)

    return out

def simplify_contour(
    points: list[tuple[float, float]], tolerance_mm: float = 0.05
) -> tuple[list[tuple[float, float]], bool]:
    """Denoise jitter, simplify recorded XY points, and detect closed loops."""
    if len(points) < 2:
        return list(points), False

    pts = np.array(points, dtype=float)
    is_closed = bool(np.linalg.norm(pts[0] - pts[-1]) < max(0.3, tolerance_mm * 3.0))

    if is_closed and len(pts) > 3:
        open_pts = pts[:-1]
        denoised = _smooth_preserve_corners(open_pts, is_closed=True, window=5)
        simplified = _rdp_recursive(denoised, tolerance_mm)
    else:
        denoised = _smooth_preserve_corners(pts, is_closed=False, window=5)
        simplified = _rdp_recursive(denoised, tolerance_mm)

    result = [(float(p[0]), float(p[1])) for p in simplified]
    return result, is_closed

def fit_cubic_beziers(
    points: list[tuple[float, float]], is_closed: bool, tension: float = 0.22
) -> list[tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]]]:
    """
    Convert a simplified polyline into smooth cubic Bezier segments `(p0, c1, c2, p3)`
    using centripetal-style tangent estimation while preserving sharp corners (>55 deg).
    """
    n = len(points)
    if n < 2:
        return []

    pts = [np.array(p, dtype=float) for p in points]
    segments = []
    count = n if is_closed else n - 1

    for i in range(count):
        p0 = pts[i]
        p3 = pts[(i + 1) % n]

        p_prev = pts[(i - 1) % n] if is_closed else (pts[i - 1] if i > 0 else p0)
        p_next = pts[(i + 2) % n] if is_closed else (pts[i + 2] if i + 2 < n else p3)

        # Preserve crisp corners if angle between incoming & outgoing edges exceeds 55 deg
        v_in0 = p0 - p_prev
        v_out0 = p3 - p0
        len_out0 = float(np.linalg.norm(v_out0))
        c1 = p0 + v_out0 * tension
        if np.linalg.norm(v_in0) > 1e-6 and len_out0 > 1e-6:
            cos_a0 = float(
                np.dot(v_in0, v_out0) / (np.linalg.norm(v_in0) * len_out0)
            )
            if cos_a0 > math.cos(math.radians(40.0)):
                tangent0 = p3 - p_prev
                t_norm0 = float(np.linalg.norm(tangent0))
                if t_norm0 > 1e-6:
                    c1 = p0 + (tangent0 / t_norm0) * (len_out0 * tension)

        v_in1 = p3 - p0
        v_out1 = p_next - p3
        len_in1 = float(np.linalg.norm(v_in1))
        c2 = p3 - v_in1 * tension
        if len_in1 > 1e-6 and np.linalg.norm(v_out1) > 1e-6:
            cos_a1 = float(
                np.dot(v_in1, v_out1) / (len_in1 * np.linalg.norm(v_out1))
            )
            if cos_a1 > math.cos(math.radians(40.0)):
                tangent1 = p_next - p0
                t_norm1 = float(np.linalg.norm(tangent1))
                if t_norm1 > 1e-6:
                    c2 = p3 - (tangent1 / t_norm1) * (len_in1 * tension)

        segments.append(
            (
                (float(p0[0]), float(p0[1])),
                (float(c1[0]), float(c1[1])),
                (float(c2[0]), float(c2[1])),
                (float(p3[0]), float(p3[1])),
            )
        )
    return segments


def _sample_beziers(
    beziers: list[tuple[tuple[float, float], tuple[float, float], tuple[float, float], tuple[float, float]]],
    steps_per_seg: int = 8,
) -> list[tuple[float, float]]:
    """Evaluate cubic Bezier segments into a dense polyline for R12 DXF export."""
    if not beziers:
        return []
    sampled: list[tuple[float, float]] = [beziers[0][0]]
    ts = np.linspace(0.0, 1.0, steps_per_seg + 1)[1:]
    for p0, c1, c2, p3 in beziers:
        a0 = np.array(p0)
        a1 = np.array(c1)
        a2 = np.array(c2)
        a3 = np.array(p3)
        for t in ts:
            mt = 1.0 - float(t)
            pt = (
                (mt ** 3) * a0
                + 3.0 * (mt ** 2) * float(t) * a1
                + 3.0 * mt * (float(t) ** 2) * a2
                + (float(t) ** 3) * a3
            )
            sampled.append((float(pt[0]), float(pt[1])))
    return sampled


def write_dxf(
    filepath: str,
    points: list[tuple[float, float]],
    is_closed: bool,
    smooth_curves: bool = False,
) -> None:
    """Write a clean R12 ASCII DXF containing a single 2D POLYLINE entity in mm."""
    flags = 1 if is_closed else 0
    lines = [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$INSUNITS",
        "70", "4",
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
        "0", "POLYLINE",
        "8", "0",
        "66", "1",
        "70", str(flags),
    ]

    for x, y in points:
        lines.extend([
            "0", "VERTEX",
            "8", "0",
            "10", f"{x:.4f}",
            "20", f"{y:.4f}",
            "30", "0.0000",
        ])

    lines.extend([
        "0", "SEQEND",
        "0", "ENDSEC",
        "0", "EOF",
    ])

    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")



def write_svg(
    filepath: str,
    points: list[tuple[float, float]],
    is_closed: bool,
    smooth_curves: bool = False,
) -> None:
    """Write a 1:1 millimeter-scaled SVG file (polyline or true cubic Bezier path)."""
    xs = [p[0] for p in points]
    ys = [p[1] for p in points]
    min_x, max_x = min(xs), max(xs)
    min_y, max_y = min(ys), max(ys)

    margin = 1.0
    width = max(1.0, (max_x - min_x) + 2.0 * margin)
    height = max(1.0, (max_y - min_y) + 2.0 * margin)

    def tx(x: float) -> float:
        return x - min_x + margin

    def ty(y: float) -> float:
        return (max_y - y) + margin

    if smooth_curves and len(points) >= 3:
        beziers = fit_cubic_beziers(points, is_closed)
        start_x, start_y = beziers[0][0]
        cmds = [f"M {tx(start_x):.4f} {ty(start_y):.4f}"]
        for _, c1, c2, p3 in beziers:
            cmds.append(
                f"C {tx(c1[0]):.4f} {ty(c1[1]):.4f}, "
                f"{tx(c2[0]):.4f} {ty(c2[1]):.4f}, "
                f"{tx(p3[0]):.4f} {ty(p3[1]):.4f}"
            )
    else:
        cmds = [f"M {tx(points[0][0]):.4f} {ty(points[0][1]):.4f}"]
        for x, y in points[1:]:
            cmds.append(f"L {tx(x):.4f} {ty(y):.4f}")

    if is_closed:
        cmds.append("Z")
    d_attr = " ".join(cmds)

    svg_content = (
        f'<?xml version="1.0" encoding="UTF-8"?>\n'
        f'<svg xmlns="http://w3.org" '
        f'width="{width:.4f}mm" height="{height:.4f}mm" '
        f'viewBox="0 0 {width:.4f} {height:.4f}">\n'
        f'  <path d="{d_attr}" fill="none" stroke="#000000" stroke-width="0.15" />\n'
        f'</svg>\n'
    )

    with open(filepath, "w", encoding="utf-8") as f:
        f.write(svg_content)


def export_contour(
    filepath: str,
    points: list[tuple[float, float]],
    tolerance_mm: float = 0.05,
    smooth_curves: bool = False,
) -> int:
    """Simplify recorded points and export them to DXF or SVG."""
    simplified, is_closed = simplify_contour(points, tolerance_mm=tolerance_mm)
    if len(simplified) < 2:
        raise ValueError("Not enough points recorded to export a valid contour.")

    ext = os.path.splitext(filepath)[1].lower()
    if ext == ".svg":
        write_svg(filepath, simplified, is_closed, smooth_curves=smooth_curves)
    else:
        write_dxf(filepath, simplified, is_closed, smooth_curves=smooth_curves)

    return len(simplified)
    
def get_default_export_path(filename: str = "scan_output.dxf") -> str:
    """Return `filename` inside the last used export directory, if saved."""
    from PySide6.QtCore import QSettings

    last_dir = str(QSettings("OpenEdgeTrace", "Paths").value("last_export_dir", ""))
    return os.path.join(last_dir, filename) if last_dir else filename

def save_last_export_dir(filepath: str) -> None:
    """Remember the directory of `filepath` for future file dialogs."""
    from PySide6.QtCore import QSettings

    QSettings("OpenEdgeTrace", "Paths").setValue(
        "last_export_dir", os.path.dirname(os.path.abspath(filepath))
    )

