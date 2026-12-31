"""
Embeddable Qt6 plugin widget for OpenEdgeTrace (v1.1.0).

Allows host applications such as OpenBurn or LinuxCNC QtVCP/QtDragon to embed
the optical edge-following interface directly, share an existing machine
connection via `MachineInterface`, and receive high-precision traced contours
through the `contourReady` signal.
"""

import numpy as np
from PySide6.QtCore import Qt, QTimer, Signal
from PySide6.QtWidgets import (
    QWidget, QVBoxLayout, QHBoxLayout, QPushButton, QLabel,
    QComboBox, QCheckBox, QGroupBox, QFormLayout, QSplitter,
    QDoubleSpinBox, QMessageBox,
)
from machine import MachineInterface, SimulatedMachine
from machine_linuxcnc import LinuxCNCMachine
from machine_linuxcnc_net import LinuxCNCNetworkMachine
from machine_grbl import GRBLMachine, list_serial_ports
from machine_network import MarlinMachine, KlipperMachine, UdpBridgeMachine
from camera_utils import list_available_cameras
from tracker import EdgeTracker
from calibration import CameraCalibrator, CalibState
from export import simplify_contour
from widgets import CameraViewport, PathPreviewWidget, SliderSpinRow, JogPadWidget


class EdgeTraceWidget(QWidget):
    """Reusable QWidget encapsulating the OpenEdgeTrace v1.1.0 vision & control UI."""

    # Emits (simplified_points_mm: list[tuple[float, float]], is_closed: bool)
    contourReady = Signal(list, bool)

    def __init__(
        self,
        external_machine: MachineInterface | None = None,
        parent: QWidget | None = None,
    ) -> None:
        super().__init__(parent)
        self._external_mode: bool = external_machine is not None
        self.machine: MachineInterface = (
            external_machine if external_machine is not None else SimulatedMachine()
        )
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
        main_layout = QHBoxLayout(self)
        ctrl_panel = QVBoxLayout()
        main_layout.addLayout(ctrl_panel, 1)

        # --- Hardware & Camera (hidden if host provides external_machine) ---
        if not self._external_mode:
            hw_box = QGroupBox("Machine && Camera")
            hw_form = QFormLayout(hw_box)
            self.backend_combo = QComboBox()
            self.backend_combo.addItems([
                "Simulator",
                "LinuxCNC (Local)",
                "LinuxCNC (TCP :5007)",
                "GRBL (Serial / TCP)",
                "Marlin (Serial)",
                "Klipper (Moonraker)",
                "Mach3 / Mach4 / UCCNC (UDP)",
            ])
            self.port_combo = QComboBox()
            self.port_combo.setEditable(True)
            self.port_combo.addItems(list_serial_ports())
            self.cam_combo = QComboBox()
            for dev_idx, label in list_available_cameras():
                self.cam_combo.addItem(label, dev_idx)
            btn_connect = QPushButton("Apply Backend")
            btn_connect.clicked.connect(self._switch_standalone_backend)
            hw_form.addRow("Backend:", self.backend_combo)
            hw_form.addRow("Port / TCP:", self.port_combo)
            hw_form.addRow("Camera:", self.cam_combo)
            hw_form.addRow(btn_connect)
            ctrl_panel.addWidget(hw_box)

        # --- Manual Jog ---
        self.jog_box = QGroupBox("Manual Jog (Hold)")
        jog_layout = QHBoxLayout(self.jog_box)
        self.jog_pad = JogPadWidget()
        self.jog_pad.jogPressed.connect(self._start_manual_jog)
        self.jog_pad.jogReleased.connect(self._stop_manual_jog)
        self.jog_pad.homeClicked.connect(self._home_machine)
        self.jog_pad.unlockClicked.connect(lambda: self._raw_cmd("$X"))
        jog_layout.addWidget(self.jog_pad)
        ctrl_panel.addWidget(self.jog_box)

        # --- Vision & Servo ---
        self.sliders_box = QGroupBox("Vision && Servo Controls")
        form = QFormLayout(self.sliders_box)
        self.view_combo = QComboBox()
        self.view_combo.addItems(["Mask (Binarized)", "Mixed (Overlay)", "Original"])
        self.chan_combo = QComboBox()
        self.chan_combo.addItems(["Gray", "Red", "Green", "Blue"])
        self.row_smooth = SliderSpinRow(1, 25, 5, " px")
        self.row_thresh = SliderSpinRow(1, 100, 50, " %")
        self.row_radius = SliderSpinRow(15, 140, 45, " px")
        self.row_feed = SliderSpinRow(1, 100, 15, " %")
        self.row_gain = SliderSpinRow(10, 200, 55, " %")
        form.addRow("View Mode:", self.view_combo)
        form.addRow("Channel:", self.chan_combo)
        form.addRow("Smoothing:", self.row_smooth)
        form.addRow("Threshold:", self.row_thresh)
        form.addRow("Look-Ahead:", self.row_radius)
        form.addRow("Feed Rate:", self.row_feed)
        form.addRow("Servo Gain:", self.row_gain)
        ctrl_panel.addWidget(self.sliders_box)

        # --- Calibration & Camera-to-Tool Offset ---
        self.cal_box = QGroupBox("Calibration && Tool Offset")
        cal_layout = QVBoxLayout(self.cal_box)
        self.off_widget = QWidget()
        off_row = QHBoxLayout(self.off_widget)
        off_row.setContentsMargins(0, 0, 0, 0)
        btn_cal = QPushButton("Run Auto-Calibration")
        btn_cal.clicked.connect(self.start_calibration)
        self.lbl_calib = QLabel(f"Calib: {self.calibrator.status_msg}")
        self.lbl_calib.setWordWrap(True)

        off_row = QHBoxLayout(self.off_widget)
        self.spin_off_x = QDoubleSpinBox()
        self.spin_off_y = QDoubleSpinBox()
        for sp in (self.spin_off_x, self.spin_off_y):
            sp.setRange(-500.0, 500.0)
            sp.setDecimals(2)
            sp.setSuffix(" mm")
        off_row.addWidget(QLabel("dX:"))
        off_row.addWidget(self.spin_off_x)
        off_row.addWidget(QLabel("dY:"))
        off_row.addWidget(self.spin_off_y)

        cal_layout.addWidget(btn_cal)
        cal_layout.addWidget(self.lbl_calib)
        cal_layout.addWidget(self.off_widget)
        ctrl_panel.addWidget(self.cal_box)
        
        # --- Trace & Send to Host ---
        self.scan_box = QGroupBox("Edge Tracing")
        scan_layout = QVBoxLayout(self.scan_box)
        
        opt_row = QHBoxLayout()
        self.chk_autostop = QCheckBox("Auto-Stop Loop")
        self.chk_autostop.setChecked(True)
        self.chk_true_edge = QCheckBox("True-Edge Corr.")
        self.chk_true_edge.setChecked(True)
        opt_row.addWidget(self.chk_autostop)
        opt_row.addWidget(self.chk_true_edge)

        tol_row = QHBoxLayout()
        tol_row.addWidget(QLabel("Simplify Tol:"))
        self.spin_tol = QDoubleSpinBox()
        self.spin_tol.setRange(0.01, 1.00)
        self.spin_tol.setSingleStep(0.01)
        self.spin_tol.setDecimals(2)
        self.spin_tol.setSuffix(" mm")
        self.spin_tol.setValue(0.05)
        tol_row.addWidget(self.spin_tol)

        self.btn_run = QPushButton("Start Edge Following")
        self.btn_run.setCheckable(True)
        self.btn_run.clicked.connect(self.toggle_run)

        act_row = QHBoxLayout()
        self.btn_clear = QPushButton("Clear")
        self.btn_clear.clicked.connect(self.clear_path)
        self.btn_send = QPushButton("Insert into Canvas")
        self.btn_send.clicked.connect(self.emit_contour_to_host)
        act_row.addWidget(self.btn_clear)
        act_row.addWidget(self.btn_send)

        self.lbl_status = QLabel("Status: Idle\nPos: X=0.00 Y=0.00\nPoints: 0")
        scan_layout.addLayout(opt_row)
        scan_layout.addLayout(tol_row)
        scan_layout.addWidget(self.btn_run)
        scan_layout.addLayout(act_row)
        scan_layout.addWidget(self.lbl_status)
        ctrl_panel.addWidget(self.scan_box)
        ctrl_panel.addStretch()

        right_splitter = QSplitter(Qt.Horizontal)
        self.viewport = CameraViewport()
        self.preview_widget = PathPreviewWidget()
        right_splitter.addWidget(self.viewport)
        right_splitter.addWidget(self.preview_widget)
        right_splitter.setSizes([600, 380])
        main_layout.addWidget(right_splitter, 3)
    def _switch_standalone_backend(self) -> None:
        self.toggle_run(False)
        self.btn_run.setChecked(False)
        self.calibrator.cancel()
        self.machine.close()
        choice = self.backend_combo.currentText()
        if choice == "Simulator":
            self.machine = SimulatedMachine()
            return
        try:
            cam_idx = int(self.cam_combo.currentData())
            target = self.port_combo.currentText().strip()
            if choice == "LinuxCNC (Local)":
                self.machine = LinuxCNCMachine(camera_index=cam_idx)
            elif choice == "LinuxCNC (TCP :5007)":
                self.machine = LinuxCNCNetworkMachine(target=target, camera_index=cam_idx)
            elif choice == "GRBL (Serial / TCP)":
                self.machine = GRBLMachine(port=target, camera_index=cam_idx)
            elif choice == "Marlin (Serial)":
                self.machine = MarlinMachine(port=target, camera_index=cam_idx)
            elif choice == "Klipper (Moonraker)":
                self.machine = KlipperMachine(base_url=target, camera_index=cam_idx)
            else:
                self.machine = UdpBridgeMachine(target=target, camera_index=cam_idx)
        except Exception as exc:
            QMessageBox.critical(self, "Connection Error", str(exc))
            self.backend_combo.setCurrentIndex(0)
            self.machine = SimulatedMachine()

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
        if hasattr(self.machine, "send_raw_command"):
            self.machine.send_raw_command("$H")

    def _raw_cmd(self, cmd: str) -> None:
        if hasattr(self.machine, "send_raw_command"):
            self.machine.send_raw_command(cmd)

    def start_calibration(self) -> None:
        self.toggle_run(False)
        self.btn_run.setChecked(False)
        self.calibrator.start(step_mm=2.0)

    def clear_path(self) -> None:
        self.recorded_points.clear()
        self._travel_dist_mm = 0.0

    def emit_contour_to_host(self) -> None:
        if len(self.recorded_points) < 2:
            QMessageBox.warning(self, "Insert Contour", "No contour recorded yet.")
            return
        simplified, is_closed = simplify_contour(
            self.recorded_points, tolerance_mm=self.spin_tol.value()
        )
        self.contourReady.emit(simplified, is_closed)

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
        self.tracker.threshold = int(round(self.row_thresh.value() * 2.54))
        self.tracker.lookahead_r = self.row_radius.value()
        feed_mm_s = self.row_feed.value() * 0.30
        gain = self.row_gain.value() / 100.0

        if isinstance(self.machine, SimulatedMachine):
            self.machine.step_physics(self.dt)

        frame = self.machine.get_camera_frame()
        _, mask = self.tracker.process_frame(frame)
        pos = self.machine.get_position()

        cal_active = self.calibrator.state not in (
            CalibState.IDLE, CalibState.DONE, CalibState.FAILED
        )
        vx_cal, vy_cal, dot_pt = self.calibrator.step(mask, pos)
        self.lbl_calib.setText(f"Calib: {self.calibrator.status_msg}")

        inner_pt = None
        outer_pt = None
        edge_offset_px = (0.0, 0.0)
        found = False

        if cal_active:
            self.machine.jog_velocity(vx_cal, vy_cal)
        elif self._manual_jog_vec is not None:
            jog_speed = max(5.0, feed_mm_s * 1.5)
            jx, jy = self._manual_jog_vec
            self.machine.jog_velocity(jx * jog_speed, jy * jog_speed)
        else:
            vx_cam, vy_cam, inner_pt, outer_pt, edge_offset_px, found = (
                self.tracker.compute_tracking_vector(mask)
            )
            if self.running:
                if found:
                    v_mach = self.calibrator.cam_to_machine @ np.array([vx_cam, vy_cam])
                    vmx, vmy = float(v_mach.item(0)), float(v_mach.item(1))
                    self.machine.jog_velocity(
                        vmx * feed_mm_s * gain,
                        vmy * feed_mm_s * gain,
                    )
                    self._record_point(pos, edge_offset_px)
                else:
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

        if self.running:
            dot_pt = None

        px, py = pos
        state_str = (
            "CALIBRATING" if cal_active
            else ("TRACKING" if self.running else ("EDGE LOCKED" if found else "IDLE"))
        )
        self.lbl_status.setText(
            f"Status: {state_str}\n"
            f"X: {px:.2f} mm | Y: {py:.2f} mm\n"
            f"Recorded Pts: {len(self.recorded_points)}"
        )
        self.viewport.update_frame(
            frame,
            mask,
            self.view_combo.currentText(),
            self.tracker.lookahead_r,
            inner_pt,
            outer_pt,
            dot_pt,
        )
        self.preview_widget.update_path(self.recorded_points)

    def _record_point(
        self, pos: tuple[float, float], edge_offset_px: tuple[float, float] = (0.0, 0.0)
    ) -> None:
        rx, ry = pos
        if self.chk_true_edge.isChecked():
            offset_mm_cam = np.array(edge_offset_px, dtype=float) * self.calibrator.mm_per_px
            offset_mm_mach = self.calibrator.cam_to_machine @ offset_mm_cam
            rx += float(offset_mm_mach.item(0))
            ry += float(offset_mm_mach.item(1))

        corrected = (
            rx - self.spin_off_x.value(),
            ry - self.spin_off_y.value(),
        )
        if not self.recorded_points:
            self.recorded_points.append(corrected)
            return
        last_x, last_y = self.recorded_points[-1]
        cur_x, cur_y = corrected
        step_dist = float(np.hypot(cur_x - last_x, cur_y - last_y))
        if step_dist > 0.15:
            self.recorded_points.append(corrected)
            self._travel_dist_mm += step_dist
            if self.chk_autostop.isChecked() and self._travel_dist_mm > 5.0:
                start_x, start_y = next(iter(self.recorded_points))
                if np.hypot(cur_x - start_x, cur_y - start_y) < 0.45:
                    self.recorded_points.append((start_x, start_y))
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

    def shutdown(self) -> None:
        """Stop timer and release camera (without closing host machine connection)."""
        self.timer.stop()
        self.machine.stop()
        if not self._external_mode:
            self.machine.close()

