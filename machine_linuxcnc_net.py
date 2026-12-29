"""
Remote LinuxCNC TCP hardware adapter (`linuxcncrsh`) for OpenEdgeTrace.

Connects over Ethernet/WiFi to a running `linuxcncrsh` server (default TCP
port 5007), authenticates via `hello`, polls Cartesian coordinates, and
drives continuous jogging using `set jog` / `set jog_stop`.
"""

import time
import socket
import threading
import numpy as np
import cv2
from machine import MachineInterface
from camera_utils import open_camera_capture

class LinuxCNCNetworkMachine(MachineInterface):
    """Hardware backend connecting to a remote LinuxCNC instance over TCP."""

    def __init__(
        self,
        target: str = "192.168.1.50:5007",
        password: str = "EMC",
        camera_index: int = 0,
    ) -> None:
        host, port = self._parse_host_port(target, default_port=5007)
        self.target_label = f"{host}:{port}"
        self.password = password

        self.sock = socket.create_connection((host, port), timeout=3.0)
        self.sock.settimeout(0.5)
        self._lock = threading.Lock()

        # Handshake with linuxcncrsh
        self._send_cmd(f"hello {self.password} OpenEdgeTrace 1.0")
        self._send_cmd("set echo off")
        self._send_cmd("set enable EMCTOO")
        self._send_cmd("set mode manual")

        self.cap: cv2.VideoCapture | None = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            self.sock.close()
            raise RuntimeError(f"Could not open camera index {camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._pos: tuple[float, float] = (0.0, 0.0)
        self._state_str: str = "Connected"
        self._last_vx: float = 0.0
        self._last_vy: float = 0.0
        self._last_cmd_time: float = 0.0

        self._polling = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    @staticmethod
    def _parse_host_port(target: str, default_port: int) -> tuple[str, int]:
        clean = target.replace("tcp://", "").strip()
        if ":" in clean:
            host, p_str = clean.rsplit(":", 1)
            return host.strip(), int(p_str.strip())
        return clean, default_port

    def _send_cmd(self, cmd: str) -> str:
        """Send a single line command to `linuxcncrsh` and read the reply line."""
        with self._lock:
            self.sock.sendall((cmd.strip() + "\r\n").encode("ascii"))
            buf = bytearray()
            while not buf.endswith(b"\n"):
                chunk = self.sock.recv(1024)
                if not chunk:
                    break
                buf.extend(chunk)
            return buf.decode("utf-8", errors="ignore").strip()

    def _poll_loop(self) -> None:
        while self._polling:
            try:
                reply = self._send_cmd("get rel_act_pos")
                # Expected format: REL_ACT_POS X Y Z ...
                parts = reply.split()
                if len(parts) >= 3 and parts[0].upper() == "REL_ACT_POS":
                    self._pos = (float(parts[1]), float(parts[2]))
                    self._state_str = "Ready"
            except Exception:
                self._state_str = "Poll Timeout"
            time.sleep(0.065)

    def get_status_reason(self) -> tuple[bool, str]:
        return True, f"LinuxCNC Net ({self.target_label}): {self._state_str}"

    def get_position(self) -> tuple[float, float]:
        return self._pos

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        now = time.monotonic()
        if (
            abs(vx_mm_s - self._last_vx) < 0.15
            and abs(vy_mm_s - self._last_vy) < 0.15
            and (now - self._last_cmd_time) < 0.10
        ):
            return

        vx_min = vx_mm_s * 60.0
        vy_min = vy_mm_s * 60.0

        try:
            if abs(vx_min) > 1.0:
                self._send_cmd(f"set jog 0 {vx_min:.2f}")
            elif abs(self._last_vx) > 0.0:
                self._send_cmd("set jog_stop 0")

            if abs(vy_min) > 1.0:
                self._send_cmd(f"set jog 1 {vy_min:.2f}")
            elif abs(self._last_vy) > 0.0:
                self._send_cmd("set jog_stop 1")
        except Exception:
            pass

        self._last_vx = vx_mm_s if abs(vx_min) > 1.0 else 0.0
        self._last_vy = vy_mm_s if abs(vy_min) > 1.0 else 0.0
        self._last_cmd_time = now

    def send_raw_command(self, cmd: str) -> None:
        """Support basic home action from UI jog pad."""
        if cmd.strip().upper() == "$H":
            try:
                self._send_cmd("set home -1")
            except Exception:
                pass

    def stop(self) -> None:
        try:
            self._send_cmd("set jog_stop 0")
            self._send_cmd("set jog_stop 1")
        except Exception:
            pass
        self._last_vx = 0.0
        self._last_vy = 0.0

    def get_camera_frame(self) -> np.ndarray:
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        return frame if ret and frame is not None else np.zeros((480, 640, 3), dtype=np.uint8)

    def close(self) -> None:
        self._polling = False
        self.stop()
        try:
            self._send_cmd("quit")
            self.sock.close()
        except Exception:
            pass
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None

