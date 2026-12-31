from export import get_default_export_path, save_last_export_dir
"""
PySide6 dockable main window for OpenEdgeTrace.

Provides three freely rearrangeable dock widgets (Controls, Camera View,
Tracking Result) with persistent window geometry/dock layout via QSettings.
"""

import os
import numpy as np
from PySide6.QtCore import Qt, QTimer, QSettings
from PySide6.QtGui import QCloseEvent, QIcon
from PySide6.QtWidgets import (
    QMainWindow, QWidget, QVBoxLayout, QHBoxLayout, QPushButton,
    QLabel, QComboBox, QCheckBox, QGroupBox, QFormLayout,
    QFileDialog, QMessageBox, QDockWidget, QScrollArea, QDoubleSpinBox
)
from machine import MachineInterface, SimulatedMachine
from machine_linuxcnc import LinuxCNCMachine
from machine_grbl import GRBLMachine, list_serial_ports
from camera_utils import list_available_cameras
from tracker import EdgeTracker
from calibration import CameraCalibrator, CalibState
from export import export_contour
from widgets import CameraViewport, PathPreviewWidget, SliderSpinRow, JogPadWidget
from machine_linuxcnc_net import LinuxCNCNetworkMachine
from machine_network import MarlinMachine, KlipperMachine, UdpBridgeMachine
from cad_dialog import CadReconstructionDialog

class MainWindow(QMainWindow):
    """Main application window with freely dockable camera, preview, and controls."""

    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("OpenEdgeTrace v1.2.1")
        self.resize(1240, 780)
        self.setDockNestingEnabled(True)

        self.machine: MachineInterface = SimulatedMachine()
        self.tracker = EdgeTracker()
        self.calibrator = CameraCalibrator()
        self.running: bool = False
        self.recorded_points: list[tuple[float, float]] = []
        self._travel_dist_mm: float = 0.0
        self._manual_jog_vec: tuple[float, float] | None = None

        self._unsaved_changes: bool = False
        self._build_ui()
        self._restore_dock_layout()
        self._restore_user_settings()


        self.dt: float = 0.033
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.update_loop)
        self.timer.start(int(self.dt * 1000))

        icon_path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "icon.png")
        if os.path.exists(icon_path):
            self.setWindowIcon(QIcon(icon_path))
    def _save_user_settings(self) -> None:
        s = QSettings("OpenEdgeTrace", "MainWindow")
        s.setValue("backend", self.backend_combo.currentText())
        s.setValue("port", self.port_combo.currentText())
        s.setValue("camera_idx", self.cam_combo.currentData())
        s.setValue("view_mode", self.view_combo.currentText())
        s.setValue("channel", self.chan_combo.currentText())
        s.setValue("smoothing", self.row_smooth.value())
        s.setValue("threshold", self.row_thresh.value())
        s.setValue("lookahead", self.row_radius.value())
        s.setValue("feed_rate", self.row_feed.value())
        s.setValue("servo_gain", self.row_gain.value())
        s.setValue("autostop", self.chk_autostop.isChecked())
        s.setValue("true_edge", self.chk_true_edge.isChecked())
        s.setValue("simplify_tol", self.spin_tol.value())
        if hasattr(self, "chk_bezier"):
            s.setValue("bezier_fit", self.chk_bezier.isChecked())

    def _restore_user_settings(self) -> None:
        s = QSettings("OpenEdgeTrace", "MainWindow")
        if s.contains("backend"):
            idx = self.backend_combo.findText(str(s.value("backend")))
            if idx >= 0:
                self.backend_combo.setCurrentIndex(idx)
        if s.contains("port"):
            self.port_combo.setCurrentText(str(s.value("port")))
        if s.contains("camera_idx"):
            cam_val = s.value("camera_idx")
            for i in range(self.cam_combo.count()):
                if str(self.cam_combo.itemData(i)) == str(cam_val):
                    self.cam_combo.setCurrentIndex(i)
                    break
        if s.contains("view_mode"):
            idx = self.view_combo.findText(str(s.value("view_mode")))
            if idx >= 0:
                self.view_combo.setCurrentIndex(idx)
        if s.contains("channel"):
            idx = self.chan_combo.findText(str(s.value("channel")))
            if idx >= 0:
                self.chan_combo.setCurrentIndex(idx)

        for key, widget in (
            ("smoothing", self.row_smooth),
            ("threshold", self.row_thresh),
            ("lookahead", self.row_radius),
            ("feed_rate", self.row_feed),
            ("servo_gain", self.row_gain),
        ):
            if s.contains(key):
                widget.setValue(int(s.value(key)))

        if s.contains("autostop"):
            self.chk_autostop.setChecked(str(s.value("autostop")).lower() == "true")
        if s.contains("true_edge"):
            self.chk_true_edge.setChecked(str(s.value("true_edge")).lower() == "true")
        if s.contains("simplify_tol"):
            self.spin_tol.setValue(float(s.value("simplify_tol")))
        if hasattr(self, "chk_bezier") and s.contains("bezier_fit"):
            self.chk_bezier.setChecked(str(s.value("bezier_fit")).lower() == "true")

    def _build_ui(self) -> None:
        # Remove empty central widget so docks can occupy the entire window freely
        self.setCentralWidget(None)

        # --- Dock 1: Controls (wrapped in QScrollArea for compact vertical layouts) ---
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        ctrl_container = QWidget()
        ctrl_panel = QVBoxLayout(ctrl_container)
        scroll.setWidget(ctrl_container)

        # Hardware & Camera
        hw_box = QGroupBox("Machine && Camera")
        hw_form = QFormLayout(hw_box)
        self.backend_combo = QComboBox()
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

        # Manual Jog Cross
        jog_box = QGroupBox("Manual Jog (Hold for Continuous)")
        jog_box_layout = QHBoxLayout(jog_box)
        self.jog_pad = JogPadWidget()
        self.jog_pad.jogPressed.connect(self._start_manual_jog)
        self.jog_pad.jogReleased.connect(self._stop_manual_jog)
        self.jog_pad.homeClicked.connect(self._home_machine)
        self.jog_pad.unlockClicked.connect(lambda: self._grbl_cmd("$X"))
        jog_box_layout.addWidget(self.jog_pad)
        ctrl_panel.addWidget(jog_box)

        # Vision & Servo Controls
        sliders_box = QGroupBox("Vision && Servo Controls")
        form = QFormLayout(sliders_box)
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
        ctrl_panel.addWidget(sliders_box)

        # Calibration
        cal_box = QGroupBox("Camera Calibration")
        cal_layout = QVBoxLayout(cal_box)
        self.btn_sim_dot = QPushButton("Sim: Move to Calib Dot")
        self.btn_sim_dot.clicked.connect(self.move_sim_to_dot)
        self.btn_calibrate = QPushButton("Run Auto-Calibration")
        self.btn_calibrate.clicked.connect(self.start_calibration)
        self.lbl_calib = QLabel(f"Calib: {self.calibrator.status_msg}")
        self.lbl_calib.setWordWrap(True)
        cal_layout.addWidget(self.btn_sim_dot)
        cal_layout.addWidget(self.btn_calibrate)
        cal_layout.addWidget(self.lbl_calib)
        ctrl_panel.addWidget(cal_box)

         # Scanning, Export & View Reset
        scan_box = QGroupBox("Edge Scanning && Export")
        scan_layout = QVBoxLayout(scan_box)

        opt_row = QHBoxLayout()
        self.chk_autostop = QCheckBox("Auto-Stop Loop")
        self.chk_autostop.setChecked(True)
        self.chk_true_edge = QCheckBox("True-Edge Corr.")
        self.chk_true_edge.setChecked(True)
        self.chk_true_edge.setToolTip(
            "Compensate residual pixel offset between crosshair and inner green edge ball"
        )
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
        self.chk_bezier = QCheckBox("Bezier Fit")
        self.chk_bezier.setChecked(True)
        self.chk_bezier.setToolTip(
            "Fit smooth cubic Bezier curves while preserving sharp corners"
        )
        tol_row.addWidget(self.chk_bezier)

        self.btn_run = QPushButton("Start Edge Following")
        self.btn_run.setCheckable(True)
        self.btn_run.clicked.connect(self.toggle_run)

        row_actions = QHBoxLayout()
        self.btn_clear = QPushButton("Clear")
        self.btn_clear.clicked.connect(self.clear_path)
        self.btn_export = QPushButton("Export DXF/SVG...")
        self.btn_export.clicked.connect(self.handle_export)
        row_actions.addWidget(self.btn_clear)
        row_actions.addWidget(self.btn_export)
        self.btn_cad_export = QPushButton("CAD Reconstruct...")
        self.btn_cad_export.clicked.connect(self.open_cad_reconstruction)
        row_actions.addWidget(self.btn_cad_export)

        row_meta = QHBoxLayout()
        btn_reset_layout = QPushButton("Reset Windows")
        btn_reset_layout.clicked.connect(self.reset_default_layout)
        btn_about = QPushButton("About")
        btn_about.clicked.connect(self.show_about)
        row_meta.addWidget(btn_reset_layout)
        row_meta.addWidget(btn_about)

        self.lbl_status = QLabel("Status: Idle\nPos: X=0.00 Y=0.00\nPoints: 0")
        scan_layout.addLayout(opt_row)
        scan_layout.addLayout(tol_row)
        scan_layout.addWidget(self.btn_run)
        scan_layout.addLayout(row_actions)
        scan_layout.addLayout(row_meta)
        scan_layout.addWidget(self.lbl_status)
        ctrl_panel.addWidget(scan_box)
        ctrl_panel.addWidget(scan_box)
        ctrl_panel.addStretch()

        self.dock_controls = QDockWidget("Controls", self)
        self.dock_controls.setObjectName("DockControls")
        self.dock_controls.setWidget(scroll)

        # --- Dock 2: Camera View ---


        # --- Dock 2: Camera View ---
        self.viewport = CameraViewport()
        self.dock_camera = QDockWidget("Camera View (Wheel: Zoom | Drag: Pan | Double-Click: Fit)", self)
        self.dock_camera.setObjectName("DockCamera")
        self.dock_camera.setWidget(self.viewport)

        # --- Dock 3: Tracking Result ---
        self.preview_widget = PathPreviewWidget()
        self.dock_preview = QDockWidget("Tracking Result (Wheel: Zoom | Drag: Pan | Double-Click: Fit)", self)
        self.dock_preview.setObjectName("DockPreview")
        self.dock_preview.setWidget(self.preview_widget)

        self.reset_default_layout()
    def reset_default_layout(self) -> None:
        """Arrange the three dock panels into the default side-by-side layout."""
        for dock in (self.dock_controls, self.dock_camera, self.dock_preview):
            dock.setFloating(False)
            dock.show()
        self.addDockWidget(Qt.LeftDockWidgetArea, self.dock_controls)
        self.addDockWidget(Qt.RightDockWidgetArea, self.dock_camera)
        self.splitDockWidget(self.dock_camera, self.dock_preview, Qt.Horizontal)
        sizes = list((320, 520, 400))
        docks = list((self.dock_controls, self.dock_camera, self.dock_preview))
        self.resizeDocks(docks, sizes, Qt.Horizontal)

    def _restore_dock_layout(self) -> None:
        settings = QSettings("OpenEdgeTrace", "MainWindow")
        geom = settings.value("geometry")
        state = settings.value("windowState")
        if geom is not None:
            self.restoreGeometry(geom)
        if state is not None:
            self.restoreState(state)

    def _start_manual_jog(self, dx: float, dy: float) -> None:
        if self.running:
            self.toggle_run(False)
            self.btn_run.setChecked(False)
        self._manual_jog_vec = (dx, dy)

    def _stop_manual_jog(self) -> None:
        self._manual_jog_vec = None
        self._unsaved_changes: bool = False
        self.machine.stop()

    def _home_machine(self) -> None:
        self._stop_manual_jog()
        if hasattr(self.machine, "send_raw_command"):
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
        self._unsaved_changes = False

    def handle_export(self) -> None:
        if len(self.recorded_points) < 2:
            QMessageBox.warning(self, "Export", "Not enough points recorded.")
            return

        self.timer.stop()
        try:
            filepath, selected_filter = QFileDialog.getSaveFileName(
                self,
                "Export Scanned Contour",
                get_default_export_path("scan_output.dxf"),
                "DXF Files (*.dxf);;SVG Files (*.svg)",
                options=QFileDialog.Option.DontUseNativeDialog,
            )
        finally:
            self.timer.start(int(self.dt * 1000))

        if not filepath:
            return
        save_last_export_dir(filepath)
        if "." not in filepath.split("/")[-1]:
            filepath += ".svg" if "SVG" in selected_filter else ".dxf"

        try:
            count = export_contour(
                filepath,
                self.recorded_points,
                tolerance_mm=self.spin_tol.value(),
                smooth_curves=self.chk_bezier.isChecked(),
            )
            self._unsaved_changes = False
            QMessageBox.information(
                self, "Export Complete", f"Saved {count} vertices to:\n{filepath}"
            )
        except Exception as exc:
            QMessageBox.critical(self, "Export Error", str(exc))
    def open_cad_reconstruction(self) -> None:
     if len(self.recorded_points) < 3:
         QMessageBox.warning(self, "CAD Reconstruction", "Not enough points recorded.")
         return
     self.timer.stop()
     try:
         dlg = CadReconstructionDialog(self.recorded_points, parent=self)
         dlg.exec()
         if dlg.exported:
             self._unsaved_changes = False
     finally:
         self.timer.start(int(self.dt * 1000))

    def show_about(self) -> None:
        QMessageBox.about(
            self,
            "About OpenEdgeTrace",
            "<h3>OpenEdgeTrace v1.2.1</h3>"
            "<p>Open-source optical edge-following &amp; CAD contour digitization "
            "for CNC routers, laser cutters, and 3D printers.</p>"
            "<p><b>Author:</b> lgitano<br>"
            "<b>License:</b> GNU General Public License v3.0 (GPL-3.0)<br>"
            "<b>Repository:</b> <a href='https://github.com/lgitano/OpenEdgeTrace'>"
            "https://github.com/lgitano/OpenEdgeTrace</a></p>"
            "<hr>"
            "<p><b>Third-Party Libraries &amp; Licenses:</b></p>"
            "<ul>"
            "<li><b>Python 3</b> — Python Software Foundation License (PSF-2.0)</li>"
            "<li><b>PySide6 (Qt for Python)</b> — LGPL-3.0 / GPL-2.0 / GPL-3.0</li>"
            "<li><b>OpenCV (opencv-python-headless)</b> — Apache License 2.0</li>"
            "<li><b>NumPy</b> — BSD 3-Clause License</li>"
            "<li><b>pySerial</b> — BSD 3-Clause License</li>"
            "</ul>"
            "<p><small>Built with zero external CAD or math dependencies "
            "(custom R12 DXF, SVG, RDP, and CAD geometry reconstruction).</small></p>",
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
            self.machine.jog_velocity(
                self._manual_jog_vec[0] * jog_speed,
                self._manual_jog_vec[1] * jog_speed,
            )
        else:
            vx_cam, vy_cam, inner_pt, outer_pt, edge_offset_px, found = (
                self.tracker.compute_tracking_vector(mask)
            )
            if self.running:
                if found:
                    v_mach = self.calibrator.cam_to_machine @ np.array([vx_cam, vy_cam])
                    vx_out, vy_out = float(v_mach[0]), float(v_mach[1])
                    self.machine.jog_velocity(
                        vx_out * feed_mm_s * gain, vy_out * feed_mm_s * gain
                    )
                    self._record_point(pos, edge_offset_px)
                else:
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

        if self.running:
            dot_pt = None

        hw_info = ""
        if hasattr(self.machine, "get_status_reason"):
            _, hw_msg = self.machine.get_status_reason()
            hw_info = f"{hw_msg}\n"

        state_str = (
            "CALIBRATING" if cal_active
            else ("TRACKING" if self.running else ("EDGE LOCKED" if found else "IDLE"))
        )
        px, py = pos
        self.lbl_status.setText(
            f"{hw_info}Status: {state_str}\n"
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
        rec_pos = pos
        if self.chk_true_edge.isChecked():
            offset_mm_cam = np.array(edge_offset_px, dtype=float) * self.calibrator.mm_per_px
            offset_mm_mach = self.calibrator.cam_to_machine @ offset_mm_cam
            rec_pos = (
                pos[0] + float(offset_mm_mach[0]),
                pos[1] + float(offset_mm_mach[1]),
            )

        if not self.recorded_points:
            self.recorded_points.append(rec_pos)
            self._unsaved_changes = True
            return

        last_x, last_y = self.recorded_points[-1]
        cur_x, cur_y = rec_pos
        step_dist = float(np.hypot(cur_x - last_x, cur_y - last_y))
        if step_dist > 0.15:
            self.recorded_points.append(rec_pos)
            self._unsaved_changes = True
            self._travel_dist_mm += step_dist
            if self.chk_autostop.isChecked() and self._travel_dist_mm > 5.0:
                start_x, start_y = next(iter(self.recorded_points))
                if np.hypot(cur_x - start_x, cur_y - start_y) < 0.45:
                    self.recorded_points.append((start_x, start_y))
                    self.toggle_run(False)
                    self.btn_run.setChecked(False)

    def closeEvent(self, event: QCloseEvent) -> None:
        if self._unsaved_changes and len(self.recorded_points) >= 2:
            reply = QMessageBox.question(
                self,
                "Unsaved Contour",
                f"You have {len(self.recorded_points)} unsaved points recorded.\n"
                "Do you want to export the contour before exiting?",
                QMessageBox.StandardButton.Save
                | QMessageBox.StandardButton.Discard
                | QMessageBox.StandardButton.Cancel,
                QMessageBox.StandardButton.Save,
            )
            if reply == QMessageBox.StandardButton.Cancel:
                event.ignore()
                return
            if reply == QMessageBox.StandardButton.Save:
                self.handle_export()
                if self._unsaved_changes:
                    event.ignore()
                    return

        settings = QSettings("OpenEdgeTrace", "MainWindow")
        self._save_user_settings()
        settings.setValue("geometry", self.saveGeometry())
        settings.setValue("windowState", self.saveState())
        self.machine.close()
        super().closeEvent(event)

