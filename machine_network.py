"""
Additional controller backends for OpenEdgeTrace:
- `MarlinMachine`: USB Serial G-code adapter for Marlin CNC/laser builds
- `KlipperMachine`: Moonraker HTTP/REST adapter for Klipper setups
- `UdpBridgeMachine`: Low-latency UDP socket adapter for Mach3, Mach4, UCCNC
"""

import time
import json
import socket
import threading
import urllib.request
import urllib.parse
import numpy as np
import cv2
from machine import MachineInterface
from camera_utils import open_camera_capture

try:
    import serial
except ImportError:
    serial = None

class MarlinMachine(MachineInterface):
    """USB Serial backend for Marlin firmware (MPCNC, LowRider, Marlin lasers)."""

    def __init__(
        self,
        port: str = "/dev/ttyUSB0",
        baudrate: int = 250000,
        camera_index: int = 0,
    ) -> None:
        if serial is None:
            raise RuntimeError("Python module 'pyserial' is required for Marlin.")

        self.port_name = port.strip()
        self.ser = serial.Serial()
        self.ser.port = self.port_name
        self.ser.baudrate = baudrate
        self.ser.timeout = 0.15
        self.ser.write_timeout = 0.2
        self.ser.open()
        self.ser.dtr = True
        time.sleep(1.5)
        self.ser.reset_input_buffer()

        self.cap: cv2.VideoCapture | None = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            self.ser.close()
            raise RuntimeError(f"Could not open camera index {camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._lock = threading.Lock()
        self._pos: tuple[float, float] = (0.0, 0.0)
        self._state: str = "Connected"
        self._last_cmd_time: float = 0.0

        self._polling = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def _poll_loop(self) -> None:
        """Query `M114` position reports from Marlin."""
        while self._polling and self.ser.is_open:
            try:
                with self._lock:
                    self.ser.write(b"M114\n")
                    while self.ser.in_waiting > 0:
                        line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                        if line.startswith("X:") and "Y:" in line:
                            self._parse_m114(line)
            except Exception:
                pass
            time.sleep(0.08)

    def _parse_m114(self, line: str) -> None:
        # Format: X:12.34 Y:56.78 Z:0.00 E:0.00 Count ...
        tokens = line.split()
        x_val, y_val = self._pos
        for tok in tokens:
            if tok.startswith("X:"):
                x_val = float(tok[2:])
            elif tok.startswith("Y:"):
                y_val = float(tok[2:])
        self._pos = (x_val, y_val)
        self._state = "Idle"

    def get_status_reason(self) -> tuple[bool, str]:
        return True, f"Marlin ({self.port_name}): {self._state}"

    def get_position(self) -> tuple[float, float]:
        return self._pos

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        now = time.monotonic()
        if (now - self._last_cmd_time) < 0.12:
            return

        speed = float(np.hypot(vx_mm_s, vy_mm_s))
        if speed < 0.05:
            return

        horizon_s = 0.14
        dx = vx_mm_s * horizon_s
        dy = vy_mm_s * horizon_s
        feed_min = max(30.0, speed * 60.0)

        gcode = f"G91\nG1 X{dx:.3f} Y{dy:.3f} F{feed_min:.1f}\nG90\n".encode("ascii")
        try:
            with self._lock:
                self.ser.write(gcode)
        except Exception:
            pass
        self._last_cmd_time = now

    def send_raw_command(self, line: str) -> None:
        cmd = "G28 X Y" if line.strip().upper() == "$H" else line.strip()
        try:
            with self._lock:
                self.ser.write((cmd + "\n").encode("ascii"))
        except Exception:
            pass

    def stop(self) -> None:
        try:
            with self._lock:
                # M410 triggers immediate quickstop in Marlin
                self.ser.write(b"M410\nG90\n")
        except Exception:
            pass

    def get_camera_frame(self) -> np.ndarray:
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        return frame if ret and frame is not None else np.zeros((480, 640, 3), dtype=np.uint8)

    def close(self) -> None:
        self._polling = False
        self.stop()
        if self.ser is not None and self.ser.is_open:
            try:
                self.ser.close()
            except Exception:
                pass
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None
class KlipperMachine(MachineInterface):
    """HTTP/REST backend for Klipper via Moonraker (`http://host:7125`)."""

    def __init__(
        self,
        base_url: str = "http://192.168.1.50:7125",
        camera_index: int = 0,
    ) -> None:
        clean = base_url.strip().rstrip("/")
        if not clean.startswith("http"):
            clean = f"http://{clean}"
        if ":" not in clean.split("//", 1)[1]:
            clean = f"{clean}:7125"
        self.base_url = clean

        # Verify Moonraker connection
        self._query_toolhead()

        self.cap: cv2.VideoCapture | None = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            raise RuntimeError(f"Could not open camera index {camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._pos: tuple[float, float] = (0.0, 0.0)
        self._state: str = "Connected"
        self._last_cmd_time: float = 0.0

        self._polling = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def _query_toolhead(self) -> tuple[float, float]:
        url = f"{self.base_url}/printer/objects/query?toolhead=position"
        req = urllib.request.urlopen(url, timeout=1.5)
        data = json.loads(req.read().decode("utf-8"))
        pos = data["result"]["status"]["toolhead"]["position"]
        return float(pos[0]), float(pos[1])

    def _send_gcode(self, script: str) -> None:
        encoded = urllib.parse.quote(script)
        url = f"{self.base_url}/printer/gcode/script?script={encoded}"
        urllib.request.urlopen(url, data=b"", timeout=1.0).read()

    def _poll_loop(self) -> None:
        while self._polling:
            try:
                self._pos = self._query_toolhead()
                self._state = "Ready"
            except Exception:
                self._state = "HTTP Timeout"
            time.sleep(0.08)

    def get_status_reason(self) -> tuple[bool, str]:
        return True, f"Klipper ({self.base_url}): {self._state}"

    def get_position(self) -> tuple[float, float]:
        return self._pos

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        now = time.monotonic()
        if (now - self._last_cmd_time) < 0.12:
            return

        speed = float(np.hypot(vx_mm_s, vy_mm_s))
        if speed < 0.05:
            return

        dx = vx_mm_s * 0.14
        dy = vy_mm_s * 0.14
        feed_min = max(30.0, speed * 60.0)
        script = f"G91\nG1 X{dx:.3f} Y{dy:.3f} F{feed_min:.1f}\nG90"

        threading.Thread(target=self._safe_gcode, args=(script,), daemon=True).start()
        self._last_cmd_time = now

    def _safe_gcode(self, script: str) -> None:
        try:
            self._send_gcode(script)
        except Exception:
            pass

    def send_raw_command(self, line: str) -> None:
        cmd = "G28 X Y" if line.strip().upper() == "$H" else line.strip()
        threading.Thread(target=self._safe_gcode, args=(cmd,), daemon=True).start()

    def stop(self) -> None:
        # Klipper accepts M112 only as emergency stop; normal motion halts when stream stops
        pass

    def get_camera_frame(self) -> np.ndarray:
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        return frame if ret and frame is not None else np.zeros((480, 640, 3), dtype=np.uint8)

    def close(self) -> None:
        self._polling = False
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None

class UdpBridgeMachine(MachineInterface):
    """
    Universal low-latency UDP socket backend for Mach3, Mach4, and UCCNC.

    Sends JSON velocity/command packets to `host:port` (default `127.0.0.1:5055`)
    and listens for `POS x y` / JSON position replies from the host macro/plugin.
    """

    def __init__(
        self,
        target: str = "127.0.0.1:5055",
        camera_index: int = 0,
    ) -> None:
        clean = target.replace("udp://", "").strip()
        if ":" in clean:
            host, p_str = clean.rsplit(":", 1)
            self.addr = (host.strip(), int(p_str.strip()))
        else:
            self.addr = (clean, 5055)

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.settimeout(0.05)

        self.cap: cv2.VideoCapture | None = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            self.sock.close()
            raise RuntimeError(f"Could not open camera index {camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._pos: tuple[float, float] = (0.0, 0.0)
        self._state: str = "Waiting for Bridge"
        self._polling = True
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()

    def _poll_loop(self) -> None:
        while self._polling:
            try:
                self.sock.sendto(b'{"cmd":"ping"}', self.addr)
                data, _ = self.sock.recvfrom(512)
                msg = json.loads(data.decode("utf-8"))
                if "x" in msg and "y" in msg:
                    self._pos = (float(msg["x"]), float(msg["y"]))
                    self._state = msg.get("state", "Connected")
            except Exception:
                pass
            time.sleep(0.05)

    def get_status_reason(self) -> tuple[bool, str]:
        return True, f"UDP Bridge ({self.addr[0]}:{self.addr[1]}): {self._state}"

    def get_position(self) -> tuple[float, float]:
        return self._pos

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        pkt = json.dumps(
            {"cmd": "jog", "vx": round(vx_mm_s, 3), "vy": round(vy_mm_s, 3)}
        ).encode("utf-8")
        try:
            self.sock.sendto(pkt, self.addr)
        except Exception:
            pass

    def send_raw_command(self, line: str) -> None:
        pkt = json.dumps({"cmd": "raw", "line": line.strip()}).encode("utf-8")
        try:
            self.sock.sendto(pkt, self.addr)
        except Exception:
            pass

    def stop(self) -> None:
        try:
            self.sock.sendto(b'{"cmd":"stop"}', self.addr)
        except Exception:
            pass

    def get_camera_frame(self) -> np.ndarray:
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        return frame if ret and frame is not None else np.zeros((480, 640, 3), dtype=np.uint8)

    def close(self) -> None:
        self._polling = False
        self.stop()
        try:
            self.sock.close()
        except Exception:
            pass
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None

