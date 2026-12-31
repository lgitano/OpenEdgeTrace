from export import get_default_export_path, save_last_export_dir
"""
Interactive CAD Geometry Reconstruction Dialog (`cad_dialog.py`) for OpenEdgeTrace.

Provides a GIMP-style live preview comparing the raw scanned contour (dashed gray)
against reconstructed CAD lines (green) and circular arcs (cyan) with real-time
sliders for angle snapping, corner detection, and arc fitting.
"""

import math
from PySide6.QtCore import Qt, QRectF
from PySide6.QtGui import QPen, QBrush, QColor, QPainterPath
from PySide6.QtWidgets import (
    QDialog, QVBoxLayout, QHBoxLayout, QGroupBox, QFormLayout,
    QDoubleSpinBox, QComboBox, QCheckBox, QPushButton, QLabel,
    QFileDialog, QMessageBox, QGraphicsPathItem, QGraphicsEllipseItem, QWidget,
)
from widgets import ZoomableGraphicsView
from cad_fit import (
    LineSegment,
    ArcSegment,
    CircleSegment,
    Primitive,
    reconstruct_cad_geometry,
    export_cad_primitives,
)

class CadPreviewView(ZoomableGraphicsView):
    """Zoomable/pannable comparison canvas showing raw scan vs. fitted CAD primitives."""

    def __init__(self) -> None:
        super().__init__(bg_hex="#121417")
        self.setMinimumSize(460, 380)

        # Raw scan overlay (dashed light gray)
        pen_raw = QPen(QColor(150, 150, 150, 160), 1.2, Qt.DashLine)
        pen_raw.setCosmetic(True)
        self._raw_item = QGraphicsPathItem()
        self._raw_item.setPen(pen_raw)
        self._scene.addItem(self._raw_item)

        # Fitted straight lines (bright green)
        pen_line = QPen(QColor(0, 235, 130), 2.2)
        pen_line.setCosmetic(True)
        self._lines_item = QGraphicsPathItem()
        self._lines_item.setPen(pen_line)
        self._scene.addItem(self._lines_item)

        # Fitted circular arcs (bright cyan)
        pen_arc = QPen(QColor(0, 200, 255), 2.4)
        pen_arc.setCosmetic(True)
        self._arcs_item = QGraphicsPathItem()
        self._arcs_item.setPen(pen_arc)
        self._scene.addItem(self._arcs_item)

        self._vertex_items: list[QGraphicsEllipseItem] = []

    def update_comparison(
        self,
        raw_points: list[tuple[float, float]],
        primitives: list[Primitive],
        show_raw: bool = True,
    ) -> None:
        raw_path = QPainterPath()
        if show_raw and raw_points:
            fx, fy = next(iter(raw_points))
            raw_path.moveTo(fx, -fy)
            for px, py in raw_points[1:]:
                raw_path.lineTo(px, -py)
        self._raw_item.setPath(raw_path)

        for dot in self._vertex_items:
            self._scene.removeItem(dot)
        self._vertex_items.clear()

        lines_path = QPainterPath()
        arcs_path = QPainterPath()

        for prim in primitives:
            if isinstance(prim, LineSegment):
                lines_path.moveTo(prim.p1[0], -prim.p1[1])
                lines_path.lineTo(prim.p2[0], -prim.p2[1])
            elif isinstance(prim, ArcSegment):
                cx, cy = prim.center
                r = prim.radius
                rect = QRectF(cx - r, -(cy + r), 2.0 * r, 2.0 * r)
                a1 = prim.start_angle_deg
                a2 = prim.end_angle_deg
                if prim.ccw:
                    span = (a2 - a1) % 360.0
                else:
                    span = -((a1 - a2) % 360.0)
                arcs_path.arcMoveTo(rect, a1)
                arcs_path.arcTo(rect, a1, span)
            elif isinstance(prim, CircleSegment):
                cx, cy = prim.center
                r = prim.radius
                arcs_path.addEllipse(QRectF(cx - r, -(cy + r), 2.0 * r, 2.0 * r))
 
            for vx, vy in (prim.p1, prim.p2):
                dot = QGraphicsEllipseItem(-3.5, -3.5, 7, 7)
                dot.setBrush(QBrush(QColor(255, 210, 0)))
                dot.setPen(Qt.NoPen)
                dot.setFlag(QGraphicsEllipseItem.ItemIgnoresTransformations, True)
                dot.setPos(vx, -vy)
                self._scene.addItem(dot)
                self._vertex_items.append(dot)

        self._lines_item.setPath(lines_path)
        self._arcs_item.setPath(arcs_path)

        bounds = self._scene.itemsBoundingRect().adjusted(-2.0, -2.0, 2.0, 2.0)
        if not bounds.isNull():
            self._scene.setSceneRect(bounds)
            if not self._user_zoomed:
                self.fitInView(bounds, Qt.KeepAspectRatio)
class CadReconstructionDialog(QDialog):
    """Modal dialog with real-time CAD geometry reconstruction and DXF/SVG export."""

    def __init__(
        self, raw_points: list[tuple[float, float]], parent: QWidget | None = None
    ) -> None:
        super().__init__(parent)
        self.setWindowTitle("CAD Geometry Reconstruction (Live Preview)")
        self.resize(960, 600)
        self.raw_points = list(raw_points)
        self.primitives: list[Primitive] = []
        self.is_closed: bool = False
        self.exported: bool = False

        self._build_ui()
        self._recompute()

    def _build_ui(self) -> None:
        root = QHBoxLayout(self)

        # Left controls
        ctrl_col = QVBoxLayout()
        box = QGroupBox("Reconstruction Parameters")
        form = QFormLayout(box)

        self.spin_simplify = QDoubleSpinBox()
        self.spin_simplify.setRange(0.01, 1.00)
        self.spin_simplify.setSingleStep(0.01)
        self.spin_simplify.setDecimals(2)
        self.spin_simplify.setSuffix(" mm")
        self.spin_simplify.setValue(0.08)

        self.spin_corner = QDoubleSpinBox()
        self.spin_corner.setRange(15.0, 85.0)
        self.spin_corner.setSingleStep(2.0)
        self.spin_corner.setDecimals(1)
        self.spin_corner.setSuffix(" deg")
        self.spin_corner.setValue(38.0)

        self.combo_snap_grid = QComboBox()
        self.combo_snap_grid.addItem("90° Orthogonal Grid", 90.0)
        self.combo_snap_grid.addItem("45° Orthogonal + Diagonal", 45.0)
        self.combo_snap_grid.addItem("15° Fine Angle Grid", 15.0)
        self.combo_snap_grid.addItem("Off (Free Angles)", 0.0)
        self.combo_snap_grid.setCurrentIndex(1)

        self.spin_snap_tol = QDoubleSpinBox()
        self.spin_snap_tol.setRange(0.0, 20.0)
        self.spin_snap_tol.setSingleStep(0.5)
        self.spin_snap_tol.setDecimals(1)
        self.spin_snap_tol.setSuffix(" deg")
        self.spin_snap_tol.setValue(6.0)

        self.chk_arcs = QCheckBox("Fit Circular Arcs (ARC)")
        self.chk_arcs.setChecked(True)

        self.spin_arc_tol = QDoubleSpinBox()
        self.spin_arc_tol.setRange(0.02, 1.00)
        self.spin_arc_tol.setSingleStep(0.02)
        self.spin_arc_tol.setDecimals(2)
        self.spin_arc_tol.setSuffix(" mm")
        self.spin_arc_tol.setValue(0.12)

        self.chk_show_raw = QCheckBox("Overlay Raw Scan (Dashed)")
        self.chk_show_raw.setChecked(True)

        form.addRow("Pre-Simplify:", self.spin_simplify)
        form.addRow("Corner Break:", self.spin_corner)
        form.addRow("Angle Grid:", self.combo_snap_grid)
        form.addRow("Angle Snap Tol:", self.spin_snap_tol)
        form.addRow(self.chk_arcs)
        form.addRow("Arc Fit Tol:", self.spin_arc_tol)
        form.addRow(self.chk_show_raw)
        ctrl_col.addWidget(box)

        self.lbl_summary = QLabel("Primitives: 0")
        self.lbl_summary.setWordWrap(True)
        ctrl_col.addWidget(self.lbl_summary)
        ctrl_col.addStretch()

        btn_row = QHBoxLayout()
        btn_export = QPushButton("Export CAD DXF/SVG...")
        btn_export.clicked.connect(self._handle_export)
        btn_close = QPushButton("Close")
        btn_close.clicked.connect(self.reject)
        btn_row.addWidget(btn_export)
        btn_row.addWidget(btn_close)
        ctrl_col.addLayout(btn_row)

        root.addLayout(ctrl_col, 1)

        # Right live preview
        self.preview = CadPreviewView()
        root.addWidget(self.preview, 3)

        # Wire live updates
        for w in (self.spin_simplify, self.spin_corner, self.spin_snap_tol, self.spin_arc_tol):
            w.valueChanged.connect(self._recompute)
        self.combo_snap_grid.currentIndexChanged.connect(self._recompute)
        self.chk_arcs.toggled.connect(self._recompute)
        self.chk_show_raw.toggled.connect(self._recompute)

    def _recompute(self) -> None:
        snap_step = float(self.combo_snap_grid.currentData())
        self.primitives, self.is_closed = reconstruct_cad_geometry(
            self.raw_points,
            simplify_tol_mm=self.spin_simplify.value(),
            corner_angle_deg=self.spin_corner.value(),
            angle_snap_step_deg=snap_step,
            angle_snap_tol_deg=self.spin_snap_tol.value(),
            arc_fit_tol_mm=self.spin_arc_tol.value(),
            enable_arcs=self.chk_arcs.isChecked(),
        )
        n_lines = sum(1 for p in self.primitives if isinstance(p, LineSegment))
        n_arcs = sum(1 for p in self.primitives if isinstance(p, (ArcSegment, CircleSegment)))
        self.lbl_summary.setText(
            f"Reconstructed Geometry:\n"
            f"- {n_lines} Straight Lines (Green)\n"
            f"- {n_arcs} Circular Arcs (Cyan)\n"
            f"- Closed Loop: {'Yes' if self.is_closed else 'No'}\n\n"
            f"Tip: Use Mouse Wheel to zoom and drag to inspect corners."
        )
        self.preview.update_comparison(
            self.raw_points, self.primitives, show_raw=self.chk_show_raw.isChecked()
        )

    def _handle_export(self) -> None:
        if not self.primitives:
            QMessageBox.warning(self, "CAD Export", "No valid CAD geometry to export.")
            return

        filepath, selected_filter = QFileDialog.getSaveFileName(
            self,
            "Export Reconstructed CAD Geometry",
            get_default_export_path("cad_reconstructed.dxf"),
            "DXF Files (*.dxf);;SVG Files (*.svg)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not filepath:
            return
        save_last_export_dir(filepath)
        if "." not in filepath.split("/")[-1]:
            filepath += ".svg" if "SVG" in selected_filter else ".dxf"

        try:
            export_cad_primitives(filepath, self.primitives, self.is_closed)
            self.exported = True
            self._unsaved_handled = True
            QMessageBox.information(
                self, "CAD Export Complete", f"Saved CAD geometry to:\n{filepath}"
            )
            self.accept()
        except Exception as exc:
            QMessageBox.critical(self, "CAD Export Error", str(exc))

