"""
LinuxCNC QtVCP / QtDragon handler for embedding OpenEdgeTrace via X11 XID.

Spawns `qtvcp_panel.py --xid <container_winId>` as a separate PySide6 process so
there is zero conflict with LinuxCNC's internal PyQt5 runtime.
"""

import os
import subprocess

class HandlerClass:
    def __init__(self, halcomp, widgets, paths):
        self.halcomp = halcomp
        self.widgets = widgets
        self.paths = paths
        self._proc = None

    def initialized__(self):
        xid = int(self.widgets.winId())
        script_path = "/opt/open-edge-trace/qtvcp_panel.py"
        if not os.path.exists(script_path):
            local_fallback = os.path.join(
                os.path.dirname(os.path.abspath(__file__)), "..", "qtvcp_panel.py"
            )
            if os.path.exists(local_fallback):
                script_path = local_fallback

        self._proc = subprocess.Popen(
            ["python3", script_path, "--xid", str(xid)]
        )

    def closing_cleanup__(self):
        if self._proc is not None and self._proc.poll() is None:
            self._proc.terminate()

def get_handlers(halcomp, widgets, paths):
    return [HandlerClass(halcomp, widgets, paths)]
