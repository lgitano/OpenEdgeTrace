"""
CAD geometry reconstruction engine (`cad_fit.py`) for OpenEdgeTrace v1.2.0.

Transforms raw scanned contours into clean geometric primitives (`LineSegment`
and `ArcSegment`) with:
- Total Least Squares (TLS) line straightening
- Configurable angle snapping (e.g., 90°, 45°, 15° increments)
- Circular arc detection & algebraic circle fitting
- Exact corner intersection stitching & R12 DXF (`LINE`/`ARC`) / SVG (`L`/`A`) export
"""

import os
import math
from dataclasses import dataclass
import numpy as np

@dataclass
class LineSegment:
    """Straight 2D CAD line segment in millimeters."""

    p1: tuple[float, float]
    p2: tuple[float, float]

    @property
    def angle_deg(self) -> float:
        dx = self.p2[0] - self.p1[0]
        dy = self.p2[1] - self.p1[1]
        return math.degrees(math.atan2(dy, dx)) % 360.0

    @property
    def length(self) -> float:
        return float(math.hypot(self.p2[0] - self.p1[0], self.p2[1] - self.p1[1]))

@dataclass
class ArcSegment:
    """Circular 2D CAD arc segment in millimeters."""

    center: tuple[float, float]
    radius: float
    start_angle_deg: float
    end_angle_deg: float
    ccw: bool
    p1: tuple[float, float]
    p2: tuple[float, float]

@dataclass
class CircleSegment:
    """Closed 2D CAD circle in millimeters."""

    center: tuple[float, float]
    radius: float

    @property
    def p1(self) -> tuple[float, float]:
        return (self.center[0] + self.radius, self.center[1])

    @property
    def p2(self) -> tuple[float, float]:
        return self.p1

Primitive = LineSegment | ArcSegment | CircleSegment


def _fit_line_tls(pts: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Fit an infinite 2D line `(mean_point, unit_direction)` via SVD."""
    mean = np.mean(pts, axis=0)
    centered = pts - mean
    if len(pts) < 2 or np.allclose(centered, 0.0):
        return mean, np.array([1.0, 0.0])
    _, _, vh = np.linalg.svd(centered, full_matrices=False)
    direction = vh[0]
    norm = float(np.linalg.norm(direction))
    return mean, (direction / norm if norm > 1e-9 else np.array([1.0, 0.0]))

def _line_line_intersection(
    p1: np.ndarray, d1: np.ndarray, p2: np.ndarray, d2: np.ndarray
) -> np.ndarray | None:
    """Intersect two infinite 2D lines `p1 + t*d1` and `p2 + u*d2`."""
    denom = d1[0] * d2[1] - d1[1] * d2[0]
    if abs(denom) < 1e-6:
        return None
    diff = p2 - p1
    t = (diff[0] * d2[1] - diff[1] * d2[0]) / denom
    return p1 + t * d1

def _fit_circle_kasa(pts: np.ndarray) -> tuple[tuple[float, float], float, float]:
    """Algebraic least-squares circle fit returning `(center, radius, rms_error)`."""
    x = pts[:, 0]
    y = pts[:, 1]
    a = np.column_stack((x, y, np.ones_like(x)))
    b = -(x ** 2 + y ** 2)
    sol, _, _, _ = np.linalg.lstsq(a, b, rcond=None)
    cx = -0.5 * float(sol[0])
    cy = -0.5 * float(sol[1])
    rad_sq = cx ** 2 + cy ** 2 - float(sol[2])
    if rad_sq <= 1e-6:
        return (cx, cy), 0.0, 999.0
    r = math.sqrt(rad_sq)
    dists = np.hypot(x - cx, y - cy)
    rms = float(np.sqrt(np.mean((dists - r) ** 2)))
    return (cx, cy), r, rms

def _split_at_corners(
    pts: np.ndarray, is_closed: bool, corner_angle_deg: float = 38.0
) -> list[np.ndarray]:
    """Split a point chain into continuous runs at sharp corners."""
    n = len(pts)
    if n < 3:
        return [pts]

    cos_thresh = math.cos(math.radians(corner_angle_deg))
    corner_indices: list[int] = []

    for i in range(n):
        if not is_closed and (i == 0 or i == n - 1):
            continue
        p_prev = pts[(i - 1) % n]
        p_curr = pts[i]
        p_next = pts[(i + 1) % n]
        v1 = p_curr - p_prev
        v2 = p_next - p_curr
        n1, n2 = float(np.linalg.norm(v1)), float(np.linalg.norm(v2))
        if n1 > 1e-6 and n2 > 1e-6:
            cos_a = float(np.clip(np.dot(v1, v2) / (n1 * n2), -1.0, 1.0))
            if cos_a < cos_thresh:
                corner_indices.append(i)

    if not corner_indices:
        return [pts]

    runs: list[np.ndarray] = []
    if is_closed:
        m = len(corner_indices)
        for k in range(m):
            start = corner_indices[k]
            end = corner_indices[(k + 1) % m]
            if end > start:
                runs.append(pts[start : end + 1])
            else:
                runs.append(np.vstack((pts[start:], pts[: end + 1])))
    else:
        cuts = [0] + corner_indices + [n - 1]
        for k in range(len(cuts) - 1):
            runs.append(pts[cuts[k] : cuts[k + 1] + 1])

    return [r for r in runs if len(r) >= 2]
def reconstruct_cad_geometry(
    raw_points: list[tuple[float, float]],
    simplify_tol_mm: float = 0.12,
    corner_angle_deg: float = 38.0,
    angle_snap_step_deg: float = 45.0,
    angle_snap_tol_deg: float = 6.0,
    arc_fit_tol_mm: float = 0.12,
    enable_arcs: bool = True,
) -> tuple[list[Primitive], bool]:
    """
    Reconstruct clean CAD lines and circular arcs from raw scanned XY points.
    """
    from export import simplify_contour

    simplified, is_closed = simplify_contour(raw_points, tolerance_mm=simplify_tol_mm)
    if len(simplified) < 2:
        return [], False

    pts = np.array(simplified, dtype=float)
    runs = _split_at_corners(pts, is_closed=is_closed, corner_angle_deg=corner_angle_deg)
    
        # Special case: closed contour with no sharp corners -> test for a full circle
    if is_closed and len(runs) == 1 and enable_arcs and len(runs[0]) >= 6:
        full_run = runs[0]
        center, radius, rms = _fit_circle_kasa(full_run)
        span_x = float(np.max(full_run[:, 0]) - np.min(full_run[:, 0]))
        span_y = float(np.max(full_run[:, 1]) - np.min(full_run[:, 1]))
        if 0.5 <= radius <= 500.0 and span_x > radius * 1.2 and span_y > radius * 1.2 and rms <= arc_fit_tol_mm * 1.5:
            return [CircleSegment(center=center, radius=radius)], True

    fitted_items: list[ArcSegment | tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]] = []

    for run in runs:
        p_start, p_end = run[0], run[-1]
        chord = float(np.linalg.norm(p_end - p_start))

        is_arc = False
        if enable_arcs and len(run) >= 4 and chord > 1.0:
            center, radius, rms = _fit_circle_kasa(run)
            v_chord = p_end - p_start
            u_chord = v_chord / chord
            rel = run - p_start
            sagitta = float(
                np.max(np.abs(rel[:, 0] * u_chord[1] - rel[:, 1] * u_chord[0]))
            )
            sweep_deg = 2.0 * math.degrees(
                math.asin(min(1.0, chord / (2.0 * max(radius, 1e-6))))
            )
            if (
                0.5 <= radius <= 120.0
                and sweep_deg >= 22.0
                and sagitta > max(0.25, arc_fit_tol_mm * 2.0)
                and rms <= arc_fit_tol_mm
            ):
                a1 = math.degrees(math.atan2(p_start[1] - center[1], p_start[0] - center[0])) % 360.0
                a2 = math.degrees(math.atan2(p_end[1] - center[1], p_end[0] - center[0])) % 360.0
                mid = run[len(run) // 2]
                cross_z = (mid[0] - p_start[0]) * (p_end[1] - mid[1]) - (mid[1] - p_start[1]) * (p_end[0] - mid[0])
                ccw = bool(cross_z > 0.0)
                fitted_items.append(
                    ArcSegment(
                        center=center,
                        radius=radius,
                        start_angle_deg=a1,
                        end_angle_deg=a2,
                        ccw=ccw,
                        p1=(float(p_start[0]), float(p_start[1])),
                        p2=(float(p_end[0]), float(p_end[1])),
                    )
                )
                is_arc = True

        if not is_arc:
            # Uniform arc-length resampling prevents corner point clusters from skewing the fit
            diffs = np.diff(run, axis=0)
            seg_lens = np.linalg.norm(diffs, axis=1)
            cum_len = np.concatenate(([0.0], np.cumsum(seg_lens)))
            total_len = float(cum_len[-1])
            if total_len > 1e-6:
                n_samples = max(10, int(total_len / 0.25))
                sample_pos = np.linspace(0.0, total_len, n_samples)
                xs = np.interp(sample_pos, cum_len, run[:, 0])
                ys = np.interp(sample_pos, cum_len, run[:, 1])
                dense_run = np.column_stack((xs, ys))
            else:
                dense_run = run

            mean_pt, direction = _fit_line_tls(dense_run)
            if np.dot(direction, p_end - p_start) < 0:
                direction = -direction

            if angle_snap_step_deg > 0.0 and angle_snap_tol_deg > 0.0:
                ang = math.degrees(math.atan2(direction[1], direction[0]))
                nearest = round(ang / angle_snap_step_deg) * angle_snap_step_deg
                if abs(ang - nearest) <= angle_snap_tol_deg:
                    rad = math.radians(nearest)
                    direction = np.array([math.cos(rad), math.sin(rad)], dtype=float)

            ep1 = mean_pt + np.dot(p_start - mean_pt, direction) * direction
            ep2 = mean_pt + np.dot(p_end - mean_pt, direction) * direction
            fitted_items.append((mean_pt, direction, ep1, ep2))

    m = len(fitted_items)
    for i in range(m):
        next_idx = (i + 1) % m
        if not is_closed and next_idx == 0:
            break
        cur = fitted_items[i]
        nxt = fitted_items[next_idx]
        if isinstance(cur, tuple) and isinstance(nxt, tuple):
            inter = _line_line_intersection(cur[0], cur[1], nxt[0], nxt[1])
            if inter is not None:
                if np.linalg.norm(inter - cur[3]) < 5.0 and np.linalg.norm(inter - nxt[2]) < 5.0:
                    fitted_items[i] = (cur[0], cur[1], cur[2], inter)
                    fitted_items[next_idx] = (nxt[0], nxt[1], inter, nxt[3])

    primitives: list[Primitive] = []
    for item in fitted_items:
        if isinstance(item, ArcSegment):
            primitives.append(item)
        else:
            _, _, ep1, ep2 = item
            primitives.append(
                LineSegment(
                    p1=(float(ep1[0]), float(ep1[1])),
                    p2=(float(ep2[0]), float(ep2[1])),
                )
            )

    return primitives, is_closed

def export_cad_primitives(filepath: str, primitives: list[Primitive], is_closed: bool) -> None:
    """Export reconstructed `LineSegment` and `ArcSegment` entities to DXF or SVG."""
    if not primitives:
        raise ValueError("No CAD primitives to export.")

    ext = os.path.splitext(filepath)[1].lower()
    if ext == ".svg":
        all_pts: list[tuple[float, float]] = []
        for prim in primitives:
            all_pts.extend([prim.p1, prim.p2])
        if isinstance(prim, (ArcSegment, CircleSegment)):
                cx, cy = prim.center
                r = prim.radius
                all_pts.extend([(cx - r, cy - r), (cx + r, cy + r)])
        xs = [p[0] for p in all_pts]
        ys = [p[1] for p in all_pts]
        min_x, max_x = min(xs), max(xs)
        min_y, max_y = min(ys), max(ys)
        margin = 1.0
        width = max(1.0, (max_x - min_x) + 2.0 * margin)
        height = max(1.0, (max_y - min_y) + 2.0 * margin)

        def tx(x: float) -> float:
            return x - min_x + margin

        def ty(y: float) -> float:
            return (max_y - y) + margin

        cmds = [f"M {tx(primitives[0].p1[0]):.4f} {ty(primitives[0].p1[1]):.4f}"]
        for prim in primitives:
            if isinstance(prim, LineSegment):
                cmds.append(f"L {tx(prim.p2[0]):.4f} {ty(prim.p2[1]):.4f}")
            elif isinstance(prim, CircleSegment):
                cx, cy = prim.center
                r = prim.radius
                cmds = [
                    f"M {tx(cx + r):.4f} {ty(cy):.4f}",
                    f"A {r:.4f} {r:.4f} 0 1 0 {tx(cx - r):.4f} {ty(cy):.4f}",
                    f"A {r:.4f} {r:.4f} 0 1 0 {tx(cx + r):.4f} {ty(cy):.4f} Z",
                ]
                break
            else:
                sweep = 0 if prim.ccw else 1
                cmds.append(
                    f"A {prim.radius:.4f} {prim.radius:.4f} 0 0 {sweep} "
                    f"{tx(prim.p2[0]):.4f} {ty(prim.p2[1]):.4f}"
                )
        if is_closed and not isinstance(primitives[0], CircleSegment):
            cmds.append("Z")


        svg = (
            f'<?xml version="1.0" encoding="UTF-8"?>\n'
            f'<svg xmlns="http://w3.org" '
            f'width="{width:.4f}mm" height="{height:.4f}mm" '
            f'viewBox="0 0 {width:.4f} {height:.4f}">\n'
            f'  <path d="{" ".join(cmds)}" fill="none" stroke="#000000" stroke-width="0.15" />\n'
            f'</svg>\n'
        )
        with open(filepath, "w", encoding="utf-8") as f:
            f.write(svg)
        return

    # R12 DXF with native LINE and ARC entities
    lines = [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$INSUNITS",
        "70", "4",
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
    ]
    for prim in primitives:
        if isinstance(prim, LineSegment):
            lines.extend([
                "0", "LINE",
                "8", "0",
                "10", f"{prim.p1[0]:.4f}",
                "20", f"{prim.p1[1]:.4f}",
                "30", "0.0000",
                "11", f"{prim.p2[0]:.4f}",
                "21", f"{prim.p2[1]:.4f}",
                "31", "0.0000",
            ])
        elif isinstance(prim, CircleSegment):
            lines.extend([
                "0", "CIRCLE",
                "8", "0",
                "10", f"{prim.center[0]:.4f}",
                "20", f"{prim.center[1]:.4f}",
                "30", "0.0000",
                "40", f"{prim.radius:.4f}",
            ])
        else:
            a_start = prim.start_angle_deg if prim.ccw else prim.end_angle_deg
            a_end = prim.end_angle_deg if prim.ccw else prim.start_angle_deg
            lines.extend([
                "0", "ARC",
                "8", "0",
                "10", f"{prim.center[0]:.4f}",
                "20", f"{prim.center[1]:.4f}",
                "30", "0.0000",
                "40", f"{prim.radius:.4f}",
                "50", f"{a_start:.4f}",
                "51", f"{a_end:.4f}",
            ])

    lines.extend(["0", "ENDSEC", "0", "EOF"])
    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")

