"""
GRBL / FluidNC serial and Ethernet (TCP) hardware adapter for OpenEdgeTrace.

Supports both USB serial ports (`/dev/ttyACM0`, `/dev/ttyUSB0`, `COM3`, `COM13`)
and raw TCP socket bridges (`tcp://192.168.1.50:23` or `192.168.1.50:8080`) used by
ESP32 / FluidNC / grblHAL Ethernet controllers.
"""

import os
import time
import glob
import socket
import threading
import numpy as np
import cv2
from machine import MachineInterface
from camera_utils import open_camera_capture

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    serial = None

def list_serial_ports() -> list[str]:
    """Return available serial ports across Linux/Windows/macOS plus TCP example."""
    found: set[str] = set()

    if serial is not None:
        for p in serial.tools.list_ports.comports(include_links=True):
            found.add(p.device)

    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*", "/dev/cu.usb*", "/dev/serial/by-id/*"):
        for path in glob.glob(pattern):
            found.add(os.path.realpath(path))

    ports = sorted(found)
    if not ports:
        ports = ["COM3"] if os.name == "nt" else ["/dev/ttyACM0", "/dev/ttyUSB0"]
    ports.append("tcp://192.168.1.50:23")
    return ports

class _TcpTransport:
    """Minimal non-blocking line-buffered TCP socket wrapper matching serial API."""

    def __init__(self, host: str, port: int, timeout: float = 2.0) -> None:
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(0.05)
        self._buf = bytearray()
        self.is_open = True

    def write(self, data: bytes) -> None:
        self.sock.sendall(data)

    @property
    def in_waiting(self) -> int:
        try:
            chunk = self.sock.recv(1024)
            if chunk:
                self._buf.extend(chunk)
        except TimeoutError:
            pass
        except BlockingIOError:
            pass
        return len(self._buf)

    def readline(self) -> bytes:
        nl = self._buf.find(b"\n")
        if nl == -1:
            line = bytes(self._buf)
            self._buf.clear()
            return line
        line = bytes(self._buf[: nl + 1])
        del self._buf[: nl + 1]
        return line

    def reset_input_buffer(self) -> None:
        self._buf.clear()

    def close(self) -> None:
        self.is_open = False
        try:
            self.sock.close()
        except Exception:
            pass

class GRBLMachine(MachineInterface):
    """Hardware backend for GRBL 1.1+ / FluidNC over USB Serial or TCP/Ethernet."""

    def __init__(
        self,
        port: str = "/dev/ttyACM0",
        baudrate: int = 115200,
        camera_index: int = 0,
    ) -> None:
        self.port_name = port.strip()
        self.baudrate = baudrate

        if self._is_tcp_target(self.port_name):
            host, tcp_port = self._parse_tcp_target(self.port_name)
            self.transport = _TcpTransport(host, tcp_port)
        else:
            if serial is None:
                raise RuntimeError(
                    "Python module 'pyserial' not found. Install via: pip install pyserial"
                )
            ser = serial.Serial(
                port=self.port_name,
                baudrate=baudrate,
                timeout=0.05,
                write_timeout=0.2,
                dsrdtr=False,
                rtscts=False,
            )
            try:
                ser.dtr = False
                ser.rts = False
            except Exception:
                pass
            time.sleep(1.5)
            self.transport = ser

        self.transport.write(b"\r\n\r\n")
        time.sleep(0.5)
        self.transport.reset_input_buffer()

        self.cap: cv2.VideoCapture | None = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = open_camera_capture(camera_index)
        if not self.cap.isOpened():
            self.cap.release()
            self.cap = None
            self.transport.close()
            raise RuntimeError(f"Could not open camera /dev/video{camera_index}.")

        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)

        self._lock = threading.Lock()
        self._state: str = "Connected"
        self._mpos: tuple[float, float] = (0.0, 0.0)
        self._wco: tuple[float, float] = (0.0, 0.0)
        self._last_cmd_time: float = 0.0

        self._polling = True
        self._pending_jogs = 0
        self._poll_thread = threading.Thread(target=self._poll_loop, daemon=True)
        self._poll_thread.start()
    @staticmethod
    def _is_tcp_target(target: str) -> bool:
        return target.startswith("tcp://") or (
            ":" in target and not target.startswith("/dev/")
        )

    @staticmethod
    def _parse_tcp_target(target: str) -> tuple[str, int]:
        clean = target.replace("tcp://", "").strip()
        host, port_str = clean.rsplit(":", 1)
        return host.strip(), int(port_str.strip())

    def _poll_loop(self) -> None:
        while self._polling and self.transport is not None and self.transport.is_open:
            try:
                with self._lock:
                    self.transport.write(b"?")
                    while self.transport.in_waiting > 0:
                        raw = self.transport.readline().decode("utf-8", errors="ignore").strip()
                        if not raw:
                            continue
                        if raw == "ok":
                            self._pending_jogs = max(0, self._pending_jogs - 1)
                        elif raw.startswith("error:") or raw.startswith("ALARM:"):
                            self._pending_jogs = 0
                            self._state = raw
                        elif raw.startswith("<") and raw.endswith(">"):
                            self._parse_status_report(raw[1:-1])
            except Exception as exc:
                self._state = f"IO Error: {exc}"
            time.sleep(0.05)

    def _parse_status_report(self, payload: str) -> None:
        parts = payload.split("|")
        if parts:
            self._state = parts[0]

        for field in parts[1:]:
            if field.startswith("MPos:"):
                coords = field[5:].split(",")
                if len(coords) >= 2:
                    self._mpos = (float(coords[0]), float(coords[1]))
            elif field.startswith("WCO:"):
                coords = field[4:].split(",")
                if len(coords) >= 2:
                    self._wco = (float(coords[0]), float(coords[1]))
            elif field.startswith("WPos:"):
                coords = field[5:].split(",")
                if len(coords) >= 2:
                    wx, wy = float(coords[0]), float(coords[1])
                    self._mpos = (wx + self._wco[0], wy + self._wco[1])

    def get_status_reason(self) -> tuple[bool, str]:
        if self._state.startswith("Alarm"):
            return False, f"GRBL: {self._state} (Unlock $X or Home $H)"
        if self._state.startswith("Hold") or self._state.startswith("Door"):
            return False, f"GRBL: {self._state}"
        return True, f"GRBL ({self.port_name}): {self._state}"

    def get_position(self) -> tuple[float, float]:
        return (
            float(self._mpos[0] - self._wco[0]),
            float(self._mpos[1] - self._wco[1]),
        )

    def jog_velocity(self, vx_mm_s: float, vy_mm_s: float) -> None:
        now = time.monotonic()
        if self._pending_jogs >= 6 or (now - self._last_cmd_time) < 0.065:
            return

        speed = float(np.hypot(vx_mm_s, vy_mm_s))
        if speed < 0.05:
            self.stop()
            return

        horizon_s = 0.09
        dx = vx_mm_s * horizon_s
        dy = vy_mm_s * horizon_s
        feed_min = max(15.0, speed * 60.0)
        cmd = f"$J=G91 G21 X{dx:.4f} Y{dy:.4f} F{feed_min:.1f}\n".encode("ascii")

        try:
            with self._lock:
                self.transport.write(cmd)
                self._pending_jogs += 1
        except Exception as exc:
            self._state = f"Write Error: {exc}"
        self._last_cmd_time = now

    def jog_step(self, dx_mm: float, dy_mm: float, feed_mm_min: float = 1200.0) -> None:
        """Execute a discrete incremental jog step (`$J=G91 G21 ...`)."""
        cmd = f"$J=G91 G21 X{dx_mm:.3f} Y{dy_mm:.3f} F{feed_mm_min:.1f}\n".encode("ascii")
        try:
            with self._lock:
                self.transport.write(cmd)
        except Exception:
            pass

    def send_raw_command(self, line: str) -> None:
        """Send a raw GRBL command such as `$H` (Home) or `$X` (Unlock)."""
        try:
            with self._lock:
                self.transport.write((line.strip() + "\n").encode("ascii"))
        except Exception:
            pass

    def stop(self) -> None:
        try:
            with self._lock:
                self.transport.write(b"\x85")
                self._pending_jogs = 0
        except Exception:
            pass

    def get_camera_frame(self) -> np.ndarray:
        if self.cap is None or not self.cap.isOpened():
            return np.zeros((480, 640, 3), dtype=np.uint8)
        ret, frame = self.cap.read()
        if not ret or frame is None:
            return np.zeros((480, 640, 3), dtype=np.uint8)
        return frame

    def close(self) -> None:
        self._polling = False
        self.stop()
        if self.transport is not None and self.transport.is_open:
            self.transport.close()
        if self.cap is not None:
            if self.cap.isOpened():
                self.cap.release()
            self.cap = None

