"""
CAD export and contour simplification utilities for OpenEdgeTrace.

Uses the Ramer-Douglas-Peucker algorithm to reduce high-frequency encoder
noise into clean polylines and exports them to standard ASCII DXF or
millimeter-scaled SVG files without external CAD dependencies.
"""

import os
import numpy as np
import cv2
import xml.etree.ElementTree as ET

def simplify_contour(
    points: list[tuple[float, float]],
    tolerance_mm: float = 0.05,
    close_threshold_mm: float = 1.0,
) -> tuple[list[tuple[float, float]], bool]:
    """
    Simplify a recorded 2D toolpath using Ramer-Douglas-Peucker approximation.
    """
    if len(points) < 3:
        return list(points), False

    pts_arr = np.array(points, dtype=np.float32)
    first_pt = pts_arr[0]
    last_pt = pts_arr[-1]
    dist_end = float(np.linalg.norm(first_pt - last_pt))
    is_closed = dist_end <= close_threshold_mm and len(points) > 10

    contour = pts_arr.reshape((-1, 1, 2))
    approx = cv2.approxPolyDP(contour, epsilon=tolerance_mm, closed=is_closed)
    simplified = [(float(pt[0][0]), float(pt[0][1])) for pt in approx]
    return simplified, is_closed

def export_to_dxf(
    filepath: str,
    points: list[tuple[float, float]],
    tolerance_mm: float = 0.05,
) -> int:
    """Export recorded coordinates as a standard R12 ASCII DXF POLYLINE."""
    simplified, is_closed = simplify_contour(points, tolerance_mm=tolerance_mm)
    if len(simplified) < 2:
        raise ValueError("Not enough points recorded to export a valid DXF path.")

    lines = [
        "0", "SECTION",
        "2", "HEADER",
        "9", "$INSUNITS",
        "70", "4",
        "0", "ENDSEC",
        "0", "SECTION",
        "2", "ENTITIES",
        "0", "POLYLINE",
        "8", "SCANNED_CONTOUR",
        "66", "1",
        "70", "1" if is_closed else "0",
    ]

    for x, y in simplified:
        lines.extend([
            "0", "VERTEX",
            "8", "SCANNED_CONTOUR",
            "10", f"{x:.6f}",
            "20", f"{y:.6f}",
            "30", "0.0",
        ])

    lines.extend([
        "0", "SEQEND",
        "0", "ENDSEC",
        "0", "EOF",
    ])

    with open(filepath, "w", encoding="ascii") as f:
        f.write("\n".join(lines) + "\n")

    return len(simplified)

def export_to_svg(
    filepath: str,
    points: list[tuple[float, float]],
    tolerance_mm: float = 0.05,
) -> int:
    """Export recorded coordinates as a 1:1 millimeter-scaled SVG path."""
    simplified, is_closed = simplify_contour(points, tolerance_mm=tolerance_mm)
    if len(simplified) < 2:
        raise ValueError("Not enough points recorded to export a valid SVG path.")

    pts = np.array(simplified, dtype=float)
    min_x, min_y = pts.min(axis=0)
    max_x, max_y = pts.max(axis=0)
    margin = 1.0
    width = max(1.0, float(max_x - min_x + 2 * margin))
    height = max(1.0, float(max_y - min_y + 2 * margin))

    svg_coords = []
    for x, y in simplified:
        sx = x - min_x + margin
        sy = (max_y - y) + margin
        svg_coords.append(f"{sx:.4f},{sy:.4f}")

    path_data = "M " + " L ".join(svg_coords) + (" Z" if is_closed else "")

    svg_ns = "http://" + "www.w3.org/2000/svg"
    root = ET.Element(
        "svg",
        {
            "xmlns": svg_ns,
            "version": "1.1",
            "width": f"{width:.3f}mm",
            "height": f"{height:.3f}mm",
            "viewBox": f"0 0 {width:.3f} {height:.3f}",
        },
    )

    ET.SubElement(
        root,
        "path",
        {
            "d": path_data,
            "fill": "none",
            "stroke": "#000000",
            "stroke-width": "0.15",
        },
    )

    tree = ET.ElementTree(root)
    ET.indent(tree, space="  ")
    tree.write(filepath, encoding="utf-8", xml_declaration=True)
    return len(simplified)


def export_contour(
    filepath: str,
    points: list[tuple[float, float]],
    tolerance_mm: float = 0.05,
) -> int:
    """Dispatch export to DXF or SVG based on file extension."""
    ext = os.path.splitext(filepath)[1].lower()
    if ext == ".svg":
        return export_to_svg(filepath, points, tolerance_mm=tolerance_mm)
    return export_to_dxf(filepath, points, tolerance_mm=tolerance_mm)

