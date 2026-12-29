"""
Custom visualization widgets and synchronized controls for OpenEdgeTrace.

Provides zoomable and pannable `QGraphicsView` viewports for both the live
camera feed and the 2D scanned toolpath preview, alongside slider-spinbox
rows and the directional jog pad.
"""

import numpy as np
import cv2
from PySide6.QtCore import Qt, Signal, QRectF
from PySide6.QtGui import QImage, QPixmap, QPainter, QPen, QBrush, QColor, QPainterPath, QWheelEvent, QMouseEvent
from PySide6.QtWidgets import (
    QWidget,
    QHBoxLayout,
    QGridLayout,
    QPushButton,
    QSlider,
    QSpinBox,
    QGraphicsView,
    QGraphicsScene,
    QGraphicsPixmapItem,
    QGraphicsPathItem,
    QGraphicsEllipseItem,
)

class SliderSpinRow(QWidget):
    """Horizontal slider paired with an editable integer SpinBox and unit suffix."""

    valueChanged = Signal(int)

    def __init__(
        self, min_val: int, max_val: int, default_val: int, suffix: str = ""
    ) -> None:
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(6)

        self.slider = QSlider(Qt.Horizontal)
        self.slider.setRange(min_val, max_val)
        self.slider.setValue(default_val)

        self.spin = QSpinBox()
        self.spin.setRange(min_val, max_val)
        self.spin.setValue(default_val)
        self.spin.setSuffix(suffix)
        self.spin.setFixedWidth(74)

        self.slider.valueChanged.connect(self.spin.setValue)
        self.spin.valueChanged.connect(self.slider.setValue)
        self.spin.valueChanged.connect(self.valueChanged.emit)

        layout.addWidget(self.slider, 1)
        layout.addWidget(self.spin)

    def value(self) -> int:
        return int(self.spin.value())

    def setValue(self, val: int) -> None:
        self.spin.setValue(val)

class JogPadWidget(QWidget):
    """Standard 2D directional navigation cross with hold-to-jog support."""

    jogPressed = Signal(float, float)
    jogReleased = Signal()
    homeClicked = Signal()
    unlockClicked = Signal()

    def __init__(self) -> None:
        super().__init__()
        root = QHBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(10)

        grid = QGridLayout()
        grid.setSpacing(3)

        btn_up = self._make_dir_btn("▲\nY+", 0.0, 1.0)
        btn_down = self._make_dir_btn("Y-\n▼", 0.0, -1.0)
        btn_left = self._make_dir_btn("◄ X-", -1.0, 0.0)
        btn_right = self._make_dir_btn("X+ ►", 1.0, 0.0)

        btn_stop = QPushButton("STOP")
        btn_stop.setFixedSize(46, 36)
        btn_stop.clicked.connect(self.jogReleased.emit)

        grid.addWidget(btn_up, 0, 1)
        grid.addWidget(btn_left, 1, 0)
        grid.addWidget(btn_stop, 1, 1)
        grid.addWidget(btn_right, 1, 2)
        grid.addWidget(btn_down, 2, 1)
        root.addLayout(grid)

        side = QHBoxLayout()
        side.setSpacing(4)
        btn_home = QPushButton("Home\n($H)")
        btn_unlock = QPushButton("Unlock\n($X)")
        for b in (btn_home, btn_unlock):
            b.setFixedSize(56, 44)
            side.addWidget(b)

        btn_home.clicked.connect(self.homeClicked.emit)
        btn_unlock.clicked.connect(self.unlockClicked.emit)
        root.addLayout(side)
        root.addStretch()

    def _make_dir_btn(self, text: str, dx: float, dy: float) -> QPushButton:
        btn = QPushButton(text)
        btn.setFixedSize(46, 36)
        btn.pressed.connect(lambda: self.jogPressed.emit(dx, dy))
        btn.released.connect(self.jogReleased.emit)
        return btn

class ZoomableGraphicsView(QGraphicsView):
    """Base QGraphicsView supporting wheel zoom, drag panning, and double-click reset."""

    def __init__(self, bg_hex: str = "#1e1e1e") -> None:
        super().__init__()
        self._scene = QGraphicsScene(self)
        self.setScene(self._scene)
        self.setRenderHint(QPainter.Antialiasing, True)
        self.setRenderHint(QPainter.SmoothPixmapTransform, True)
        self.setDragMode(QGraphicsView.ScrollHandDrag)
        self.setTransformationAnchor(QGraphicsView.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.AnchorViewCenter)
        self.setStyleSheet(f"background-color: {bg_hex}; border: 1px solid #444;")
        self._user_zoomed: bool = False

    def reset_view(self) -> None:
        """Reset zoom/pan to fit the entire scene content."""
        self._user_zoomed = False
        rect = self._scene.itemsBoundingRect()
        if not rect.isNull():
            self.fitInView(rect, Qt.KeepAspectRatio)

    def wheelEvent(self, event: QWheelEvent) -> None:
        factor = 1.2 if event.angleDelta().y() > 0 else (1.0 / 1.2)
        self._user_zoomed = True
        self.scale(factor, factor)

    def mouseDoubleClickEvent(self, event: QMouseEvent) -> None:
        self.reset_view()
        super().mouseDoubleClickEvent(event)
class CameraViewport(ZoomableGraphicsView):
    """Zoomable and pannable live camera feed with vector overlays."""

    def __init__(self) -> None:
        super().__init__(bg_hex="#1e1e1e")
        self.setMinimumSize(280, 220)
        self._pixmap_item = QGraphicsPixmapItem()
        self._scene.addItem(self._pixmap_item)

    def update_frame(
        self,
        frame: np.ndarray,
        mask: np.ndarray,
        view_mode: str,
        lookahead_r: int,
        inner_pt: tuple[int, int] | None,
        outer_pt: tuple[int, int] | None,
        dot_pt: tuple[float, float] | None,
    ) -> None:
        if view_mode == "Original":
            vis = frame.copy()
        elif view_mode == "Mask (Binarized)":
            vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        else:
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            mask_bgr[:, :, 1] = 0
            vis = cv2.addWeighted(frame, 0.65, mask_bgr, 0.35, 0)

        h, w, _ = vis.shape
        cx, cy = w // 2, h // 2
        inner_r = max(12, int(lookahead_r * 0.45))

        # Outer look-ahead circle & inner centering zone
        cv2.circle(vis, (cx, cy), lookahead_r, (0, 200, 255), 1)
        cv2.circle(vis, (cx, cy), inner_r, (0, 180, 90), 1)

        # Center crosshair
        cv2.line(vis, (cx - 10, cy), (cx + 10, cy), (220, 220, 220), 1)
        cv2.line(vis, (cx, cy - 10), (cx, cy + 10), (220, 220, 220), 1)

        # Dual-ball overlay: Green (inner edge lock) -> Blue (outer look-ahead)
        if inner_pt is not None and outer_pt is not None:
            cv2.line(vis, inner_pt, outer_pt, (0, 220, 255), 2)
        elif outer_pt is not None:
            cv2.line(vis, (cx, cy), outer_pt, (0, 220, 255), 2)

        if inner_pt is not None:
            cv2.circle(vis, inner_pt, 6, (0, 255, 80), -1)
            cv2.circle(vis, inner_pt, 7, (0, 80, 20), 1)

        if outer_pt is not None:
            cv2.circle(vis, outer_pt, 6, (255, 130, 0), -1)
            cv2.circle(vis, outer_pt, 7, (80, 30, 0), 1)

        if dot_pt is not None:
            dx, dy = int(round(dot_pt[0])), int(round(dot_pt[1]))
            cv2.circle(vis, (dx, dy), 8, (255, 200, 0), 2)

        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        qimg = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888)
        self._pixmap_item.setPixmap(QPixmap.fromImage(qimg))
        self._scene.setSceneRect(0, 0, w, h)

        if not self._user_zoomed:
            self.fitInView(self._pixmap_item, Qt.KeepAspectRatio)

class PathPreviewWidget(ZoomableGraphicsView):
    """Zoomable and pannable vector preview of the recorded 2D toolpath."""

    def __init__(self) -> None:
        super().__init__(bg_hex="#141414")
        self.setMinimumSize(240, 200)

        pen_path = QPen(QColor(0, 220, 120), 0.15)
        pen_path.setCosmetic(True)
        pen_path.setWidthF(2.0)

        self._path_item = QGraphicsPathItem()
        self._path_item.setPen(pen_path)
        self._scene.addItem(self._path_item)

        self._start_dot = QGraphicsEllipseItem()
        self._start_dot.setBrush(QBrush(QColor(0, 180, 255)))
        self._start_dot.setPen(Qt.NoPen)
        self._start_dot.setFlag(QGraphicsEllipseItem.ItemIgnoresTransformations, True)
        self._start_dot.setRect(-4, -4, 8, 8)
        self._scene.addItem(self._start_dot)

        self._head_dot = QGraphicsEllipseItem()
        self._head_dot.setBrush(QBrush(QColor(255, 60, 60)))
        self._head_dot.setPen(Qt.NoPen)
        self._head_dot.setFlag(QGraphicsEllipseItem.ItemIgnoresTransformations, True)
        self._head_dot.setRect(-4, -4, 8, 8)
        self._scene.addItem(self._head_dot)

    def update_path(self, points: list[tuple[float, float]]) -> None:
        path = QPainterPath()
        if not points:
            self._path_item.setPath(path)
            self._start_dot.setVisible(False)
            self._head_dot.setVisible(False)
            return

        # Flip Y in scene coordinates so +Y machine coordinates point upward
        first_x, first_y = next(iter(points))
        path.moveTo(first_x, -first_y)
        for px, py in points[1:]:
            path.lineTo(px, -py)

        last_x, last_y = points[-1]
        self._path_item.setPath(path)

        self._start_dot.setPos(first_x, -first_y)
        self._start_dot.setVisible(True)
        self._head_dot.setPos(last_x, -last_y)
        self._head_dot.setVisible(True)

        bounds = path.boundingRect().adjusted(-1.5, -1.5, 1.5, 1.5)
        self._scene.setSceneRect(bounds)
        if not self._user_zoomed:
            self.fitInView(bounds, Qt.KeepAspectRatio)

