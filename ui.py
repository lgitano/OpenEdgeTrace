"""
PySide6 graphical user interface for OpenScanCNC.

Provides live camera visualization (Original, Mask, Mixed overlay), real-time
parameter sliders, and closed-loop motion execution.
"""

import math
import numpy as np
import cv2
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QImage, QPixmap
from PySide6.QtWidgets import (
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QPushButton,
    QSlider,
    QLabel,
    QComboBox,
    QGroupBox,
    QFormLayout,
)
from machine import SimulatedMachine
from tracker import EdgeTracker


class MainWindow(QMainWindow):
    """Main application window housing controls and live vision feedback."""

    def __init__(self) -> None:
        """Initialize machine backend, tracker, calibration matrix, and UI."""
        super().__init__()
        self.setWindowTitle("OpenScanCNC - Scanything Prototype")
        self.resize(1000, 650)

        self.machine = SimulatedMachine()
        self.tracker = EdgeTracker()
        self.running: bool = False
        self.recorded_points: list[tuple[float, float]] = []

        # 2x2 rotation matrix mapping camera unit vectors to machine XY axes
        ang = math.radians(-self.machine.camera_angle_deg)
        self.cam_to_machine: np.ndarray = np.array(
            [
                [math.cos(ang), -math.sin(ang)],
                [math.sin(ang), math.cos(ang)],
            ]
        )

        self._build_ui()

        # Run control and vision loop at ~30 Hz
        self.dt: float = 0.033
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(int(self.dt * 1000))

    def _build_ui(self) -> None:
        """Construct all Qt widgets and layouts."""
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)

        # Left control sidebar
        ctrl_panel = QVBoxLayout()
        main_layout.addLayout(ctrl_panel, 1)

        self.view_combo = QComboBox()
        self.view_combo.addItems(["Mixed (Overlay)", "Mask (Binarized)", "Original"])
        ctrl_panel.addWidget(QLabel("Display Mode:"))
        ctrl_panel.addWidget(self.view_combo)

        sliders_box = QGroupBox("Image & Servo Controls")
        form = QFormLayout(sliders_box)

        self.slider_smooth = self._make_slider(1, 25, 5)
        self.slider_thresh = self._make_slider(1, 254, 128)
        self.slider_feed = self._make_slider(1, 30, 10)
        self.slider_gain = self._make_slider(10, 200, 100)

        form.addRow("Smoothing:", self.slider_smooth)
        form.addRow("Threshold:", self.slider_thresh)
        form.addRow("Feed Rate:", self.slider_feed)
        form.addRow("Servo Gain:", self.slider_gain)
        ctrl_panel.addWidget(sliders_box)

        self.btn_run = QPushButton("Start Edge Following")
        self.btn_run.setCheckable(True)
        self.btn_run.clicked.connect(self.toggle_run)
        ctrl_panel.addWidget(self.btn_run)

        self.btn_reset = QPushButton("Reset Simulation")
        self.btn_reset.clicked.connect(self.reset_sim)
        ctrl_panel.addWidget(self.btn_reset)

        self.lbl_status = QLabel("Status: Idle\nPos: X=0.00 Y=0.00\nPoints: 0")
        ctrl_panel.addWidget(self.lbl_status)
        ctrl_panel.addStretch()

        # Right live camera viewport
        self.video_label = QLabel()
        self.video_label.setAlignment(Qt.AlignCenter)
        self.video_label.setStyleSheet(
            "background-color: #1e1e1e; border: 1px solid #444;"
        )
        main_layout.addWidget(self.video_label, 3)

    @staticmethod
    def _make_slider(min_v: int, max_v: int, val: int) -> QSlider:
        """Create a horizontal QSlider with specified range and default value."""
        slider = QSlider(Qt.Horizontal)
        slider.setRange(min_v, max_v)
        slider.setValue(val)
        return slider

    def toggle_run(self, checked: bool) -> None:
        """Start or stop closed-loop edge tracking."""
        self.running = checked
        if checked:
            self.btn_run.setText("STOP")
            self.tracker.reset_direction()
        else:
            self.btn_run.setText("Start Edge Following")
            self.machine.stop()

    def reset_sim(self) -> None:
        """Stop motion, reset the virtual machine, and clear recorded points."""
        self.toggle_run(False)
        self.btn_run.setChecked(False)
        self.machine = SimulatedMachine()
        self.recorded_points.clear()

    def update_loop(self) -> None:
        """Execute one vision, servo-control, and UI rendering tick."""
        self.tracker.smoothing = self.slider_smooth.value()
        self.tracker.threshold = self.slider_thresh.value()
        feed_mm_s = float(self.slider_feed.value())
        gain = self.slider_gain.value() / 100.0

        self.machine.step_physics(self.dt)
        frame = self.machine.get_camera_frame()
        _, mask = self.tracker.process_frame(frame)

        vx_cam, vy_cam, target_pt, found = self.tracker.compute_tracking_vector(mask)

        if self.running:
            if found:
                # Transform camera vector into machine axes and apply velocity
                v_mach = self.cam_to_machine @ np.array([vx_cam, vy_cam])
                self.machine.jog_velocity(
                    float(v_mach[0] * feed_mm_s * gain),
                    float(v_mach[1] * feed_mm_s * gain),
                )
                pos = self.machine.get_position()
                if not self.recorded_points or np.hypot(
                    pos[0] - self.recorded_points[-1][0],
                    pos[1] - self.recorded_points[-1][1],
                ) > 0.2:
                    self.recorded_points.append(pos)
            else:
                # Stop automatically if edge is lost
                self.toggle_run(False)
                self.btn_run.setChecked(False)

        # Render selected view mode
        mode = self.view_combo.currentText()
        if mode == "Original":
            vis = frame.copy()
        elif mode == "Mask (Binarized)":
            vis = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
        else:
            mask_bgr = cv2.cvtColor(mask, cv2.COLOR_GRAY2BGR)
            mask_bgr[:, :, 1] = 0
            vis = cv2.addWeighted(frame, 0.65, mask_bgr, 0.35, 0)

        # Draw crosshair, look-ahead circle, and target lock indicator
        h, w, _ = vis.shape
        cx, cy = w // 2, h // 2
        cv2.circle(vis, (cx, cy), self.tracker.lookahead_r, (0, 200, 255), 1)
        cv2.line(vis, (cx - 12, cy), (cx + 12, cy), (0, 255, 0), 1)
        cv2.line(vis, (cx, cy - 12), (cx, cy + 12), (0, 255, 0), 1)

        if target_pt is not None:
            cv2.line(vis, (cx, cy), target_pt, (0, 0, 255), 2)
            cv2.circle(vis, target_pt, 5, (0, 0, 255), -1)

        x, y = self.machine.get_position()
        state_str = (
            "TRACKING" if self.running else ("EDGE LOCKED" if found else "NO EDGE")
        )
        self.lbl_status.setText(
            f"Status: {state_str}\n"
            f"Machine X: {x:.2f} mm\n"
            f"Machine Y: {y:.2f} mm\n"
            f"Recorded Pts: {len(self.recorded_points)}"
        )

        rgb = cv2.cvtColor(vis, cv2.COLOR_BGR2RGB)
        qimg = QImage(rgb.data, w, h, 3 * w, QImage.Format_RGB888)
        self.video_label.setPixmap(QPixmap.fromImage(qimg))

