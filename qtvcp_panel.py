"""
Native LinuxCNC QtVCP / QtDragon embeddable tab (`qtvcp_panel.py`) for OpenEdgeTrace v1.2.0.

Uses a dockable QMainWindow layout (top control bar + side-by-side resizable
Camera View and Tracking Result docks) and includes an on-demand camera toggle
so `/dev/videoX` can be shared cleanly with LinuxCNC's built-in CAMVIEW tab.
"""

import sys
import argparse
from PySide6.QtCore import Qt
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
from export import export_contour
from cad_dialog import CadReconstructionDialog

def _create_linuxcnc_or_sim_machine(camera_index: int = 0) -> tuple[MachineInterface, str]:
    """Connect to native LinuxCNC NML if available, else fall back to simulator."""
    try:
        from machine_linuxcnc import LinuxCNCMachine

        return LinuxCNCMachine(camera_index=camera_index), "<b>LinuxCNC NML Connected</b>"
    except Exception as exc:
        return SimulatedMachine(), f"<b>Simulator Mode</b> ({exc})"

class OpenEdgeTraceQtVCPWindow(QMainWindow):
    """Dockable QMainWindow tailored for embedding inside LinuxCNC QtDragon / AXIS."""

    def __init__(self, camera_index: int = -1) -> None:
        super().__init__()
        self.setWindowTitle("OpenEdgeTrace — LinuxCNC Tab")
        self.setDockNestingEnabled(True)

        cams = list_available_cameras()
        if camera_index < 0:
            camera_index = cams[0][0] if cams else 0

        cams = list_available_cameras()
        if camera_index < 0:
            camera_index = cams[0][0] if cams else 0
        self.machine, status_html = _create_linuxcnc_or_sim_machine(
            camera_index=camera_index
        )

        # --- Top Bar Widget (Controls + Camera Selector + Export) ---
        top_container = QWidget()
        top_layout = QVBoxLayout(top_container)
        top_layout.setContentsMargins(6, 4, 6, 4)

        bar = QHBoxLayout()
        mode_lbl = QLabel(status_html)

        self.cam_combo = QComboBox()
        for dev_idx, label in cams:
            self.cam_combo.addItem(label, dev_idx)
        for i in range(self.cam_combo.count()):
            if int(self.cam_combo.itemData(i)) == camera_index:
                self.cam_combo.setCurrentIndex(i)
                break

        btn_cam_refresh = QPushButton("↻")
        btn_cam_refresh.setFixedWidth(28)
        btn_cam_refresh.setToolTip("Rescan /dev/video* devices")
        btn_cam_refresh.clicked.connect(self._refresh_cameras)

        self.btn_cam_toggle = QPushButton("Camera: Active")
        self.btn_cam_toggle.setCheckable(True)
        self.btn_cam_toggle.setChecked(True)
        self.btn_cam_toggle.setToolTip(
            "Release /dev/videoX when using LinuxCNC's built-in CAMVIEW tab"
        )
        self.btn_cam_toggle.clicked.connect(self._toggle_camera_stream)

        btn_reset = QPushButton("Reset Layout")
        btn_reset.clicked.connect(self._reset_layout)
        btn_cad = QPushButton("CAD Reconstruct...")
        btn_cad.clicked.connect(self._open_cad_dialog)
        btn_export = QPushButton("Save DXF / SVG...")
        btn_export.clicked.connect(self._export_direct)

        bar.addWidget(mode_lbl)
        bar.addSpacing(12)
        bar.addWidget(QLabel("Camera:"))
        bar.addWidget(self.cam_combo)
        bar.addWidget(btn_cam_refresh)
        bar.addWidget(self.btn_cam_toggle)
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

        # Re-arrange EdgeTraceWidget's control panels horizontally across the top dock
        ctrl_strip = QHBoxLayout()
        ctrl_strip.addWidget(self.trace_widget.sliders_box, 2)
        ctrl_strip.addWidget(self.trace_widget.cal_box, 1)
        ctrl_strip.addWidget(self.trace_widget.scan_box, 1)
        top_layout.addLayout(ctrl_strip)

        self.dock_controls = QDockWidget("Edge Trace Controls", self)
        self.dock_controls.setWidget(top_container)

        self.dock_camera = QDockWidget("Camera View (Wheel: Zoom | Drag: Pan)", self)
        self.dock_camera.setWidget(self.trace_widget.viewport)

        self.dock_preview = QDockWidget("Tracking Result (Wheel: Zoom | Drag: Pan)", self)
        self.dock_preview.setWidget(self.trace_widget.preview_widget)

        self.cam_combo.currentIndexChanged.connect(self._switch_camera)
        self._reset_layout()
    def _reset_layout(self) -> None:
        for d in (self.dock_controls, self.dock_camera, self.dock_preview):
            d.setFloating(False)
            d.show()
        self.addDockWidget(Qt.TopDockWidgetArea, self.dock_controls)
        self.addDockWidget(Qt.BottomDockWidgetArea, self.dock_camera)
        self.splitDockWidget(self.dock_camera, self.dock_preview, Qt.Horizontal)
        self.resizeDocks([self.dock_controls, self.dock_camera], [210, 480], Qt.Vertical)
        self.resizeDocks([self.dock_camera, self.dock_preview], [560, 460], Qt.Horizontal)

    def _refresh_cameras(self) -> None:
        self.cam_combo.blockSignals(True)
        self.cam_combo.clear()
        for dev_idx, label in list_available_cameras():
            self.cam_combo.addItem(label, dev_idx)
        self.cam_combo.blockSignals(False)
        self._switch_camera()

    def _toggle_camera_stream(self, active: bool) -> None:
        if not active:
            self.btn_cam_toggle.setText("Camera: Released (Free for CAMVIEW)")
            if hasattr(self.machine, "cap") and self.machine.cap is not None:
                self.machine.cap.release()
                self.machine.cap = None
        else:
            self.btn_cam_toggle.setText("Camera: Active")
            self._switch_camera()

    def _switch_camera(self) -> None:
        if not self.btn_cam_toggle.isChecked():
            return
        if self.cam_combo.count() == 0:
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
            "linuxcnc_trace.dxf",
            "DXF Files (*.dxf);;SVG Files (*.svg)",
            options=QFileDialog.Option.DontUseNativeDialog,
        )
        if not filepath:
            return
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
        parent_win = QWindow.fromWinId(args.xid)
        panel.setWindowFlags(Qt.FramelessWindowHint)
        panel.winId()
        if panel.windowHandle() is not None and parent_win is not None:
            panel.windowHandle().setParent(parent_win)

    panel.resize(1080, 700)
    panel.show()
    sys.exit(app.exec())

if __name__ == "__main__":
    main()

