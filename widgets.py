"""
Custom visualization widgets and synchronized slider-spinbox controls
for OpenEdgeTrace.
"""

import numpy as np
import cv2
from PySide6.QtCore import Qt, Signal
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QWidget,
    QHBoxLayout,
    QGridLayout,
    QPushButton,
    QSlider,
    QSpinBox,
    QLabel,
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

class CameraViewport(QLabel):
    """Displays the live camera feed with tracking and calibration overlays."""

    def __init__(self) -> None:
        super().__init__()
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("background-color: #1e1e1e; border: 1px solid #444;")

    def update_frame(
        self,
        frame: np.ndarray,
        mask: np.ndarray,
        view_mode: str,
        lookahead_r: int,
        target_pt: tuple[int, int] | None,
        dot_pt: tuple[float, float] | None,
    ) -> None:
        """Composite the selected view mode with vector overlays and render."""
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

        cv2.circle(vis, (cx, cy), lookahead_r, (0, 200, 255), 1)
        cv2.line(vis, (cx - 12, cy), (cx + 12, cy), (0, 255, 0), 1)
        cv2.line(vis, (cx, cy - 12), (cx, cy + 12), (0, 255, 0), 1)

        if target_pt is not None:
            cv2.line(vis, (cx, cy), target_pt, (0, 0, 255), 2)
            cv2.circle(vis, target_pt, 5, (0, 0, 255), -1)

        if dot_pt is not None:
            dx, dy = int(round(dot_pt[0])), int(round(dot_pt[1]))
            cv2.circle(vis, (dx, dy), 8, (255, 200, 0), 2)

        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        qimg = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888)
        self.setPixmap(QPixmap.fromImage(qimg))

class PathPreviewWidget(QLabel):
    """Renders a dynamically scaled 2D plot of the recorded toolpath."""

    def __init__(self) -> None:
        super().__init__()
        self.setMinimumSize(220, 180)
        self.setAlignment(Qt.AlignCenter)
        self.setStyleSheet("background-color: #141414; border: 1px solid #444;")

    def update_path(self, points: list[tuple[float, float]]) -> None:
        """Auto-scale and draw recorded XY points onto the preview canvas."""
        pw = max(220, self.width() - 4)
        ph = max(180, self.height() - 4)
        canvas = np.full((ph, pw, 3), 20, dtype=np.uint8)

        if len(points) >= 2:
            pts = np.array(points, dtype=float)
            min_xy = pts.min(axis=0)
            max_xy = pts.max(axis=0)
            span = np.maximum(max_xy - min_xy, 1e-3)
            margin = 24.0
            scale = float(min((pw - 2 * margin) / span[0], (ph - 2 * margin) / span[1]))

            # Center the contour inside the preview pane
            offset_x = (pw - span[0] * scale) * 0.5
            offset_y = (ph - span[1] * scale) * 0.5

            norm_pts = np.empty_like(pts, dtype=np.int32)
            norm_pts[:, 0] = ((pts[:, 0] - min_xy[0]) * scale + offset_x).astype(np.int32)
            norm_pts[:, 1] = (ph - ((pts[:, 1] - min_xy[1]) * scale + offset_y)).astype(np.int32)

            cv2.polylines(
                canvas, [norm_pts.reshape((-1, 1, 2))], False, (0, 220, 120), 2
            )
            # Mark start point (blue) and current head position (red)
            cv2.circle(canvas, tuple(norm_pts[0]), 4, (255, 180, 0), -1)
            cv2.circle(canvas, tuple(norm_pts[-1]), 4, (0, 80, 255), -1)

        qimg = QImage(canvas.data, pw, ph, 3 * pw, QImage.Format_RGB888)
        self.setPixmap(QPixmap.fromImage(qimg))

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

