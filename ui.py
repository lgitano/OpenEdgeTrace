"""
PySide6 graphical user interface for OpenEdgeTrace (v0.4.0).
"""

import numpy as np
from PySide6.QtCore import QTimer, Signal
from PySide6.QtGui import QCloseEvent
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtGui import QCloseEvent
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QGridLayout,
    QPushButton, QLabel, QComboBox, QCheckBox, QGroupBox,
    QFormLayout, QFileDialog, QMessageBox, QSplitter,
)
from machine import MachineInterface, SimulatedMachine
from machine_linuxcnc import LinuxCNCMachine
from machine_grbl import GRBLMachine, list_serial_ports
from camera_utils import list_available_cameras
from tracker import EdgeTracker
from calibration import CameraCalibrator, CalibState
from export import export_contour
from widgets import CameraViewport, PathPreviewWidget, SliderSpinRow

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

class MainWindow(QMainWindow):
    """Main application window housing controls, live vision, and path preview."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("OpenEdgeTrace v0.4.0")
        self.resize(1160, 760)

        self.machine: MachineInterface = SimulatedMachine()
        self.tracker = EdgeTracker()
        self.calibrator = CameraCalibrator()
        self.running: bool = False
        self.recorded_points: list[tuple[float, float]] = []
        self._travel_dist_mm: float = 0.0
        self._manual_jog_vec: tuple[float, float] | None = None
        
        self._build_ui()

        self.dt: float = 0.033
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(int(self.dt * 1000))

    def _build_ui(self) -> None:
        central = QWidget()
        self.setCentralWidget(central)
        main_layout = QHBoxLayout(central)

        ctrl_panel = QVBoxLayout()
        main_layout.addLayout(ctrl_panel, 1)

        # --- Hardware & Camera ---
        hw_box = QGroupBox("Machine && Camera")
        hw_form = QFormLayout(hw_box)
        self.backend_combo = QComboBox()
        self.backend_combo.addItems(["Simulator", "LinuxCNC (Live)", "GRBL"])

        port_row = QHBoxLayout()
        self.port_combo = QComboBox()
        self.port_combo.setEditable(True)
        self.port_combo.addItems(list_serial_ports())
        btn_refresh = QPushButton("↻")
        btn_refresh.setFixedWidth(30)
        btn_refresh.clicked.connect(
            lambda: (self.port_combo.clear(), self.port_combo.addItems(list_serial_ports()))
        )
        port_row.addWidget(self.port_combo)
        port_row.addWidget(btn_refresh)

        self.cam_combo = QComboBox()
        for dev_idx, label in list_available_cameras():
            self.cam_combo.addItem(label, dev_idx)
        self.btn_connect = QPushButton("Apply Backend")
        self.btn_connect.clicked.connect(self.switch_backend)
        hw_form.addRow("Backend:", self.backend_combo)
        hw_form.addRow("Port / TCP:", port_row)
        hw_form.addRow("Camera:", self.cam_combo)
        hw_form.addRow(self.btn_connect)
        ctrl_panel.addWidget(hw_box)

        # --- Manual Jog Cross ---
        jog_box = QGroupBox("Manual Jog (Hold for Continuous)")
        jog_box_layout = QHBoxLayout(jog_box)
        self.jog_pad = JogPadWidget()
        self.jog_pad.jogPressed.connect(self._start_manual_jog)
        self.jog_pad.jogReleased.connect(self._stop_manual_jog)
        self.jog_pad.homeClicked.connect(self._home_machine)
        self.jog_pad.unlockClicked.connect(lambda: self._grbl_cmd("$X"))
        jog_box_layout.addWidget(self.jog_pad)
        ctrl_panel.addWidget(jog_box)

        # --- Vision & Servo ---
        sliders_box = QGroupBox("Vision && Servo Controls")
        form = QFormLayout(sliders_box)
        self.view_combo = QComboBox()
        self.view_combo.addItems(["Mask (Binarized)", "Mixed (Overlay)", "Original"])
        self.chan_combo = QComboBox()
        self.chan_combo.addItems(["Gray", "Red", "Green", "Blue"])
        self.row_smooth = SliderSpinRow(1, 25, 5, " px")
        self.row_thresh = SliderSpinRow(1, 100, 50, " %")
        self.row_radius = SliderSpinRow(15, 140, 65, " px")
        self.row_feed = SliderSpinRow(1, 100, 20, " %")
        self.row_gain = SliderSpinRow(10, 200, 65, " %")
        form.addRow("View Mode:", self.view_combo)
        form.addRow("Channel:", self.chan_combo)
        form.addRow("Smoothing:", self.row_smooth)
        form.addRow("Threshold:", self.row_thresh)
        form.addRow("Look-Ahead:", self.row_radius)
        form.addRow("Feed Rate:", self.row_feed)
        form.addRow("Servo Gain:", self.row_gain)
        ctrl_panel.addWidget(sliders_box)

        # --- Calibration ---
        cal_box = QGroupBox("Camera Calibration")
        cal_layout = QVBoxLayout(cal_box)
        self.btn_sim_dot = QPushButton("Sim: Move to Calib Dot")
        self.btn_sim_dot.clicked.connect(self.move_sim_to_dot)
        self.btn_calibrate = QPushButton("Run Auto-Calibration")
        self.btn_calibrate.clicked.connect(self.start_calibration)
        self.lbl_calib = QLabel("Calib: Uncalibrated (0°)")
        self.lbl_calib.setWordWrap(True)
        cal_layout.addWidget(self.btn_sim_dot)
        cal_layout.addWidget(self.btn_calibrate)
        cal_layout.addWidget(self.lbl_calib)
        ctrl_panel.addWidget(cal_box)

        # --- Scanning & Export ---
        scan_box = QGroupBox("Edge Scanning && Export")
        scan_layout = QVBoxLayout(scan_box)
        self.chk_autostop = QCheckBox("Auto-Stop at Closed Loop")
        self.chk_autostop.setChecked(True)
        self.btn_run = QPushButton("Start Edge Following")
        self.btn_run.setCheckable(True)
        self.btn_run.clicked.connect(self.toggle_run)

        row_actions = QHBoxLayout()
        self.btn_clear = QPushButton("Clear")
        self.btn_clear.clicked.connect(self.clear_path)
        self.btn_export = QPushButton("Export DXF/SVG...")
        self.btn_export.clicked.connect(self.handle_export)
        self.btn_about = QPushButton("About")
        self.btn_about.clicked.connect(self.show_about)
        row_actions.addWidget(self.btn_clear)
        row_actions.addWidget(self.btn_export)
        row_actions.addWidget(self.btn_about)

        self.lbl_status = QLabel("Status: Idle\nPos: X=0.00 Y=0.00\nPoints: 0")
        scan_layout.addWidget(self.chk_autostop)
        scan_layout.addWidget(self.btn_run)
        scan_layout.addLayout(row_actions)
        scan_layout.addWidget(self.lbl_status)
        ctrl_panel.addWidget(scan_box)
        ctrl_panel.addStretch()

        right_splitter = QSplitter(Qt.Horizontal)
        self.viewport = CameraViewport()
        self.preview_widget = PathPreviewWidget()
        right_splitter.addWidget(self.viewport)
        right_splitter.addWidget(self.preview_widget)
        right_splitter.setSizes([640, 420])

        main_layout.addWidget(right_splitter, 3)

    def _start_manual_jog(self, dx: float, dy: float) -> None:
        if self.running:
            self.toggle_run(False)
            self.btn_run.setChecked(False)
        self._manual_jog_vec = (dx, dy)

    def _stop_manual_jog(self) -> None:
        self._manual_jog_vec = None
        self.machine.stop()

    def _home_machine(self) -> None:
        self._stop_manual_jog()
        if isinstance(self.machine, GRBLMachine):
            self.machine.send_raw_command("$H")
        elif isinstance(self.machine, LinuxCNCMachine):
            self.machine.cmd.home(-1)

    def _grbl_cmd(self, cmd: str) -> None:
        if isinstance(self.machine, GRBLMachine):
            self.machine.send_raw_command(cmd)


    def switch_backend(self) -> None:
        self.toggle_run(False)
        self.btn_run.setChecked(False)
        self.calibrator.cancel()
        self.machine.close()

        choice = self.backend_combo.currentText()
        if choice == "Simulator":
            self.machine = SimulatedMachine()
            self.btn_sim_dot.setEnabled(True)
            return

        try:
            cam_idx = int(self.cam_combo.currentData())
            if choice == "LinuxCNC (Live)":
                self.machine = LinuxCNCMachine(camera_index=cam_idx)
            else:
                self.machine = GRBLMachine(
                    port=self.port_combo.currentText(), camera_index=cam_idx
                )
            self.btn_sim_dot.setEnabled(False)
        except Exception as exc:
            QMessageBox.critical(self, "Connection Error", str(exc))
            self.backend_combo.setCurrentIndex(0)
            self.machine = SimulatedMachine()
            self.btn_sim_dot.setEnabled(True)

    def move_sim_to_dot(self) -> None:
        if isinstance(self.machine, SimulatedMachine):
            self.toggle_run(False)
            self.btn_run.setChecked(False)
            self.machine.move_near_calibration_dot()

    def start_calibration(self) -> None:
        self.toggle_run(False)
        self.btn_run.setChecked(False)
        self.calibrator.start(step_mm=2.0)

    def clear_path(self) -> None:
        self.recorded_points.clear()
        self._travel_dist_mm = 0.0

    def handle_export(self) -> None:
        if len(self.recorded_points) < 2:
            QMessageBox.warning(self, "Export", "Not enough points recorded.")
            return

        # Pause 30 Hz timer and bypass native GTK dialog to avoid Linux freeze
        self.timer.stop()
        try:
            filepath, selected_filter = QFileDialog.getSaveFileName(
                self,
                "Export Scanned Contour",
                "scan_output.dxf",
                "DXF Files (*.dxf);;SVG Files (*.svg)",
                options=QFileDialog.Option.DontUseNativeDialog,
            )
        finally:
            self.timer.start(int(self.dt * 1000))

        if not filepath:
            return
        if "." not in filepath.split("/")[-1]:
            filepath += ".svg" if "SVG" in selected_filter else ".dxf"

        try:
            count = export_contour(filepath, self.recorded_points, tolerance_mm=0.05)
            QMessageBox.information(
                self, "Export Complete", f"Saved {count} vertices to:\n{filepath}"
            )
        except Exception as exc:
            QMessageBox.critical(self, "Export Error", str(exc))

    def show_about(self) -> None:
        QMessageBox.information(
            self,
            "About OpenEdgeTrace",
            "<h3>OpenEdgeTrace v0.4.0</h3>"
            "<p>Open-source optical template scanner and closed-loop edge follower "
            "for CNC routers and laser engravers.</p>"
            "<p><b>Supported Backends:</b><br>"
            "&bull; LinuxCNC 2.9 / 2.10 (Native Python NML)<br>"
            "&bull; GRBL 1.1+ / FluidNC (USB Serial &amp; TCP/Ethernet)<br>"
            "&bull; Built-in Physics Simulator</p>"
            "<p>Built with Python, PySide6 (Qt6), and OpenCV.</p>",
        )

    def toggle_run(self, checked: bool) -> None:
        self.running = checked
        if checked:
            self.calibrator.cancel()
            self.btn_run.setText("STOP")
            self.tracker.reset_direction()
            self._travel_dist_mm = 0.0
        else:
            self.btn_run.setText("Start Edge Following")
            self.machine.stop()

    def update_loop(self) -> None:
        self.tracker.channel = self.chan_combo.currentText()
        self.tracker.smoothing = self.row_smooth.value()
        # Map 1..100 % threshold slider to 0..255 grayscale
        self.tracker.threshold = int(round(self.row_thresh.value() * 2.54))
        self.tracker.lookahead_r = self.row_radius.value()
        # Map 1..100 % feed slider to 0.3..30.0 mm/s
        feed_mm_s = self.row_feed.value() * 0.30
        gain = self.row_gain.value() / 100.0

        if isinstance(self.machine, SimulatedMachine):
            self.machine.step_physics(self.dt)

        frame = self.machine.get_camera_frame()
        _, mask = self.tracker.process_frame(frame)
        pos = self.machine.get_position()

        cal_active = self.calibrator.state not in (
            CalibState.IDLE,
            CalibState.DONE,
            CalibState.FAILED,
        )
        vx_cal, vy_cal, dot_pt = self.calibrator.step(mask, pos)
        self.lbl_calib.setText(f"Calib: {self.calibrator.status_msg}")

        target_pt = None
        found = False

        if cal_active:
            self.machine.jog_velocity(vx_cal, vy_cal)
        elif self._manual_jog_vec is not None:
            jog_speed = max(5.0, feed_mm_s * 1.5)
            self.machine.jog_velocity(
                self._manual_jog_vec[0] * jog_speed,
                self._manual_jog_vec[1] * jog_speed,
            )
        else:
            vx_cam, vy_cam, target_pt, found = self.tracker.compute_tracking_vector(mask)
            if self.running:
                if found:
                    v_mach = self.calibrator.cam_to_machine @ np.array([vx_cam, vy_cam])
                    vx_out, vy_out = float(v_mach[0]), float(v_mach[1])
                    self.machine.jog_velocity(
                        vx_out * feed_mm_s * gain,
                        vy_out * feed_mm_s * gain,
                    )
                    self._record_point(pos)
                else:
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

        hw_info = ""
        if isinstance(self.machine, (LinuxCNCMachine, GRBLMachine)):
            _, hw_msg = self.machine.get_status_reason()
            hw_info = f"{hw_msg}\n"

        state_str = (
            "CALIBRATING"
            if cal_active
            else ("TRACKING" if self.running else ("EDGE LOCKED" if found else "IDLE"))
        )
        px, py = pos
        self.lbl_status.setText(
            f"{hw_info}Status: {state_str}\n"
            f"X: {px:.2f} mm | Y: {py:.2f} mm\n"
            f"Recorded Pts: {len(self.recorded_points)}"
        )
        if self.running:
            dot_pt = None

        self.viewport.update_frame(
            frame,
            mask,
            self.view_combo.currentText(),
            self.tracker.lookahead_r,
            target_pt,
            dot_pt,
        )
        self.preview_widget.update_path(self.recorded_points)

    def _record_point(self, pos: tuple[float, float]) -> None:
        if not self.recorded_points:
            self.recorded_points.append(pos)
            return
        last_x, last_y = self.recorded_points[-1]
        cur_x, cur_y = pos
        step_dist = float(np.hypot(cur_x - last_x, cur_y - last_y))
        if step_dist > 0.2:
            self.recorded_points.append(pos)
            self._travel_dist_mm += step_dist
            if self.chk_autostop.isChecked() and self._travel_dist_mm > 5.0:
                start_x, start_y = next(iter(self.recorded_points))
                if np.hypot(cur_x - start_x, cur_y - start_y) < 0.5:
                    self.recorded_points.append((start_x, start_y))
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

    def closeEvent(self, event: QCloseEvent) -> None:
        self.machine.close()
        super().closeEvent(event)

