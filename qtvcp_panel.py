"""
Native LinuxCNC QtVCP / QtDragon embeddable tab (`qtvcp_panel.py`) for OpenEdgeTrace.

Provides a compact dockable QMainWindow layout (top control bar + resizable
Camera View and Tracking Result docks) with a Show/Hide Camera toggle so
the tracking canvas can span the full tab width alongside LinuxCNC CAMVIEW.
"""

import sys
import time
import argparse
from PySide6.QtCore import Qt, QSettings
from PySide6.QtGui import QWindow
from PySide6.QtWidgets import (
    QApplication,
    QMainWindow,
    QWidget,
    QVBoxLayout,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QComboBox,
    QDockWidget,
    QFileDialog,
    QMessageBox,
)
from machine import MachineInterface, SimulatedMachine
from camera_utils import list_available_cameras, open_camera_capture
from plugin_widget import EdgeTraceWidget
from export import export_contour, get_default_export_path, save_last_export_dir
from cad_dialog import CadReconstructionDialog


def _create_linuxcnc_or_sim_machine(camera_index: int = 0) -> tuple[MachineInterface, str]:
    """Connect to native LinuxCNC NML if available, else fall back to simulator."""
    try:
        from machine_linuxcnc import LinuxCNCMachine

        return LinuxCNCMachine(camera_index=camera_index), "<b>LinuxCNC NML Connected</b>"
    except Exception as exc:
        sim = SimulatedMachine()
        try:
            sim.cap = open_camera_capture(camera_index)
        except Exception:
            sim.cap = None
        return sim, f"<b>Simulator Mode</b> ({exc})"


class OpenEdgeTraceQtVCPWindow(QMainWindow):
    """Dockable QMainWindow tailored for embedding inside LinuxCNC QtDragon / AXIS."""

    def __init__(self, camera_index: int = -1) -> None:
        super().__init__()
        self.setWindowTitle("OpenEdgeTrace — LinuxCNC Tab")
        self.setDockNestingEnabled(True)
        self.setDockOptions(
            QMainWindow.AllowNestedDocks
            | QMainWindow.AllowTabbedDocks
            | QMainWindow.AnimatedDocks
        )

        cams = list_available_cameras()
        time.sleep(0.2)
        if camera_index < 0:
            camera_index = cams[0][0] if cams else 0

        self.machine, status_html = _create_linuxcnc_or_sim_machine(
            camera_index=camera_index
        )

        # --- Compact Top Control Widget ---
        top_container = QWidget()
        top_layout = QVBoxLayout(top_container)
        top_layout.setContentsMargins(4, 2, 4, 2)
        top_layout.setSpacing(3)

        bar = QHBoxLayout()
        bar.setSpacing(6)
        mode_lbl = QLabel(status_html)

        self.cam_combo = QComboBox()
        for dev_idx, label in cams:
            self.cam_combo.addItem(label, dev_idx)
        for i in range(self.cam_combo.count()):
            if int(self.cam_combo.itemData(i)) == camera_index:
                self.cam_combo.setCurrentIndex(i)
                break

        btn_cam_refresh = QPushButton("↻")
        btn_cam_refresh.setFixedWidth(26)
        btn_cam_refresh.setToolTip("Rescan /dev/video* devices")
        btn_cam_refresh.clicked.connect(self._refresh_cameras)

        self.btn_cam_toggle = QPushButton("Camera: Active")
        self.btn_cam_toggle.setCheckable(True)
        self.btn_cam_toggle.setChecked(True)
        self.btn_cam_toggle.setToolTip("Release /dev/videoX for LinuxCNC CAMVIEW")
        self.btn_cam_toggle.clicked.connect(self._toggle_camera_stream)

        self.btn_cam_view = QPushButton("Hide Camera View")
        self.btn_cam_view.setCheckable(True)
        self.btn_cam_view.setChecked(True)
        self.btn_cam_view.setToolTip("Hide camera dock so Tracking Result uses full tab width")
        self.btn_cam_view.toggled.connect(self._toggle_camera_dock)

        btn_reset = QPushButton("Reset Layout")
        btn_reset.clicked.connect(self._reset_layout)
        btn_cad = QPushButton("CAD Reconstruct...")
        btn_cad.clicked.connect(self._open_cad_dialog)
        btn_export = QPushButton("Save DXF / SVG...")
        btn_export.clicked.connect(self._export_direct)

        bar.addWidget(mode_lbl)
        bar.addWidget(QLabel("Cam:"))
        bar.addWidget(self.cam_combo)
        bar.addWidget(btn_cam_refresh)
        bar.addWidget(self.btn_cam_toggle)
        bar.addWidget(self.btn_cam_view)
        bar.addStretch()
        bar.addWidget(btn_reset)
        bar.addWidget(btn_cad)
        bar.addWidget(btn_export)
        top_layout.addLayout(bar)

        # Core EdgeTraceWidget (hide redundant Manual Jog, Tool Offset & Host Insert button)
        self.trace_widget = EdgeTraceWidget(external_machine=self.machine, parent=self)
        self.trace_widget.jog_box.hide()
        self.trace_widget.off_widget.hide()
        self.trace_widget.btn_send.hide()
        self.trace_widget.contourReady.connect(lambda *_: self._open_cad_dialog())

        # Re-layout Vision & Servo sliders into a compact 2-column grid
        from PySide6.QtWidgets import QGridLayout
        import shiboken6

        old_form = self.trace_widget.sliders_box.layout()
        if old_form is not None:
            while old_form.count():
                item = old_form.takeAt(0)
                if item.widget() is not None and isinstance(item.widget(), QLabel):
                    item.widget().deleteLater()
            shiboken6.delete(old_form)

        compact_grid = QGridLayout(self.trace_widget.sliders_box)
        compact_grid.setContentsMargins(6, 2, 6, 2)
        compact_grid.setHorizontalSpacing(8)
        compact_grid.setVerticalSpacing(2)
        compact_grid.addWidget(QLabel("View:"), 0, 0)
        compact_grid.addWidget(self.trace_widget.view_combo, 0, 1)
        compact_grid.addWidget(QLabel("Channel:"), 1, 0)
        compact_grid.addWidget(self.trace_widget.chan_combo, 1, 1)
        compact_grid.addWidget(QLabel("Smooth:"), 2, 0)
        compact_grid.addWidget(self.trace_widget.row_smooth, 2, 1)
        compact_grid.addWidget(QLabel("Thresh:"), 3, 0)
        compact_grid.addWidget(self.trace_widget.row_thresh, 3, 1)

        compact_grid.addWidget(QLabel("Look-Ahead:"), 0, 2)
        compact_grid.addWidget(self.trace_widget.row_radius, 0, 3)
        compact_grid.addWidget(QLabel("Feed Rate:"), 1, 2)
        compact_grid.addWidget(self.trace_widget.row_feed, 1, 3)
        compact_grid.addWidget(QLabel("Servo Gain:"), 2, 2)
        compact_grid.addWidget(self.trace_widget.row_gain, 2, 3)
        compact_grid.setRowStretch(4, 1)

        # Compact Calibration box aligned to top
        if self.trace_widget.cal_box.layout() is not None:
            cal_lay = self.trace_widget.cal_box.layout()
            cal_lay.setContentsMargins(6, 2, 6, 2)
            cal_lay.setSpacing(3)
            cal_lay.setAlignment(Qt.AlignTop)

        # Split Edge Tracing box into 2 columns: left controls, right DRO/Status
        old_scan = self.trace_widget.scan_box.layout()
        if old_scan is not None:
            while old_scan.count():
                item = old_scan.takeAt(0)
                if item.layout() is not None:
                    while item.layout().count():
                        sub = item.layout().takeAt(0)
                        if sub.widget() is not None and isinstance(sub.widget(), QLabel):
                            sub.widget().deleteLater()
            shiboken6.delete(old_scan)

        scan_split = QHBoxLayout(self.trace_widget.scan_box)
        scan_split.setContentsMargins(6, 2, 6, 2)
        scan_split.setSpacing(8)

        scan_left = QVBoxLayout()
        scan_left.setSpacing(3)
        btn_row = QHBoxLayout()
        btn_row.addWidget(self.trace_widget.btn_run)
        btn_row.addWidget(self.trace_widget.btn_clear)
        chk_row = QHBoxLayout()
        chk_row.addWidget(self.trace_widget.chk_autostop)
        chk_row.addWidget(self.trace_widget.chk_true_edge)
        tol_row = QHBoxLayout()
        tol_row.addWidget(QLabel("Simplify:"))
        tol_row.addWidget(self.trace_widget.spin_tol)

        scan_left.addLayout(btn_row)
        scan_left.addLayout(chk_row)
        scan_left.addLayout(tol_row)
        scan_left.addStretch()

        self.trace_widget.lbl_status.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        scan_split.addLayout(scan_left, 2)
        scan_split.addWidget(self.trace_widget.lbl_status, 1)

        ctrl_strip = QHBoxLayout()
        ctrl_strip.setSpacing(6)
        ctrl_strip.addWidget(self.trace_widget.sliders_box, 3)
        ctrl_strip.addWidget(self.trace_widget.cal_box, 1)
        ctrl_strip.addWidget(self.trace_widget.scan_box, 2)
        top_layout.addLayout(ctrl_strip)

        dock_features = (
            QDockWidget.DockWidgetMovable
            | QDockWidget.DockWidgetFloatable
            | QDockWidget.DockWidgetClosable
        )
        self.dock_controls = QDockWidget("Edge Trace Controls", self)
        self.dock_controls.setObjectName("dock_qtvcp_controls")
        self.dock_controls.setAllowedAreas(Qt.AllDockWidgetAreas)
        self.dock_controls.setFeatures(dock_features)
        self.dock_controls.setWidget(top_container)

        self.dock_camera = QDockWidget("Camera View (Wheel: Zoom | Drag: Pan)", self)
        self.dock_camera.setObjectName("dock_qtvcp_camera")
        self.dock_camera.setAllowedAreas(Qt.AllDockWidgetAreas)
        self.dock_camera.setFeatures(dock_features)
        self.dock_camera.setWidget(self.trace_widget.viewport)

        self.dock_preview = QDockWidget("Tracking Result (Wheel: Zoom | Drag: Pan)", self)
        self.dock_preview.setObjectName("dock_qtvcp_preview")
        self.dock_preview.setAllowedAreas(Qt.AllDockWidgetAreas)
        self.dock_preview.setFeatures(dock_features)
        self.dock_preview.setWidget(self.trace_widget.preview_widget)

        self.cam_combo.currentIndexChanged.connect(self._switch_camera)
        self._reset_layout()
        self._restore_layout()
    def _reset_layout(self) -> None:
        for d in (self.dock_controls, self.dock_camera, self.dock_preview):
            d.setFloating(False)
            d.show()
        self.btn_cam_view.setChecked(True)
        self.addDockWidget(Qt.TopDockWidgetArea, self.dock_controls)
        self.addDockWidget(Qt.BottomDockWidgetArea, self.dock_camera)
        self.splitDockWidget(self.dock_camera, self.dock_preview, Qt.Horizontal)
        self.resizeDocks([self.dock_controls, self.dock_camera], [125, 440], Qt.Vertical)
        self.resizeDocks([self.dock_camera, self.dock_preview], [480, 560], Qt.Horizontal)

    def _restore_layout(self) -> None:
        s = QSettings("OpenEdgeTrace", "QtVCPPanel")
        if s.contains("windowState"):
            self.restoreState(s.value("windowState"))
        self.btn_cam_view.setChecked(self.dock_camera.isVisible())

    def _toggle_camera_dock(self, visible: bool) -> None:
        self.dock_camera.setVisible(visible)
        self.btn_cam_view.setText("Hide Camera View" if visible else "Show Camera View")

    def _refresh_cameras(self) -> None:
        self.cam_combo.blockSignals(True)
        self.cam_combo.clear()
        for dev_idx, label in list_available_cameras():
            self.cam_combo.addItem(label, dev_idx)
        self.cam_combo.blockSignals(False)
        self._switch_camera()

    def _toggle_camera_stream(self, active: bool) -> None:
        if not active:
            self.btn_cam_toggle.setText("Camera: Released")
            if hasattr(self.machine, "cap") and self.machine.cap is not None:
                self.machine.cap.release()
                self.machine.cap = None
        else:
            self.btn_cam_toggle.setText("Camera: Active")
            self._switch_camera()

    def _switch_camera(self) -> None:
        if not self.btn_cam_toggle.isChecked() or self.cam_combo.count() == 0:
            return
        cam_idx = int(self.cam_combo.currentData())
        if hasattr(self.machine, "cap"):
            if self.machine.cap is not None:
                self.machine.cap.release()
            try:
                self.machine.cap = open_camera_capture(cam_idx)
            except Exception:
                self.machine.cap = None

    def _open_cad_dialog(self) -> None:
        pts = self.trace_widget.recorded_points
        if len(pts) < 3:
            QMessageBox.information(
                self, "CAD Reconstruction", "Record at least 3 contour points first."
            )
            return
        self.trace_widget.timer.stop()
        try:
            dlg = CadReconstructionDialog(pts, parent=self)
            dlg.exec()
        finally:
            self.trace_widget.timer.start(int(self.trace_widget.dt * 1000))

    def _export_direct(self) -> None:
        pts = self.trace_widget.recorded_points
        if len(pts) < 2:
            QMessageBox.information(self, "Export", "Not enough points recorded.")
            return
        filepath, selected_filter = QFileDialog.getSaveFileName(
            self,
            "Export Scanned Contour",
            get_default_export_path("linuxcnc_trace.dxf"),
            "DXF Files (*.dxf);;SVG Files (*.svg)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not filepath:
            return
        save_last_export_dir(filepath)
        if "." not in filepath.split("/")[-1]:
            filepath += ".svg" if "SVG" in selected_filter else ".dxf"
        try:
            tol = self.trace_widget.spin_tol.value()
            count = export_contour(filepath, pts, tolerance_mm=tol)
            QMessageBox.information(
                self, "Export Complete", f"Saved {count} vertices to:\n{filepath}"
            )
        except Exception as exc:
            QMessageBox.critical(self, "Export Error", str(exc))

    def closeEvent(self, event) -> None:
        QSettings("OpenEdgeTrace", "QtVCPPanel").setValue("windowState", self.saveState())
        self.trace_widget.shutdown()
        super().closeEvent(event)


def main() -> None:
    parser = argparse.ArgumentParser(description="OpenEdgeTrace LinuxCNC QtVCP Tab")
    parser.add_argument("--xid", type=int, default=0)
    parser.add_argument("--camera", type=int, default=-1)
    args, qt_args = parser.parse_known_args()

    app = QApplication([sys.argv[0]] + qt_args)
    app.setStyle("Fusion")

    panel = OpenEdgeTraceQtVCPWindow(camera_index=args.camera)

    if args.xid:
        from PySide6.QtCore import QTimer

        parent_win = QWindow.fromWinId(args.xid)
        panel.setWindowFlags(Qt.FramelessWindowHint)
        panel.winId()
        if panel.windowHandle() is not None and parent_win is not None:
            panel.windowHandle().setParent(parent_win)

            def _sync_parent_size() -> None:
                pw, ph = parent_win.width(), parent_win.height()
                if pw > 100 and ph > 100 and (panel.width() != pw or panel.height() != ph):
                    panel.setGeometry(0, 0, pw, ph)

            _sync_parent_size()
            sync_timer = QTimer(panel)
            sync_timer.timeout.connect(_sync_parent_size)
            sync_timer.start(250)
    else:
        panel.resize(1280, 720)

    panel.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()

