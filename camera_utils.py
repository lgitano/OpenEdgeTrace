"""
Cross-platform camera discovery utilities for OpenEdgeTrace.

Uses `/sys/class/video4linux` with `CAP_V4L2` on Linux and probes available
camera indices via OpenCV's native platform backends (`DSHOW` on Windows,
`AVFOUNDATION` on macOS) on other operating systems.
"""

import os
import sys
import glob
import cv2

def open_camera_capture(camera_index: int) -> cv2.VideoCapture:
    """Open an OpenCV VideoCapture using the best backend for the current OS."""
    if sys.platform.startswith("linux"):
        if not os.path.exists(f"/dev/video{camera_index}"):
            return cv2.VideoCapture()
        cap = cv2.VideoCapture(camera_index, cv2.CAP_V4L2)
        if cap.isOpened():
            return cap
        cap.release()
        return cv2.VideoCapture()

    if sys.platform == "win32":
        cap = cv2.VideoCapture(camera_index, cv2.CAP_DSHOW)
        if cap.isOpened():
            return cap
        cap.release()
    elif sys.platform == "darwin":
        cap = cv2.VideoCapture(camera_index, cv2.CAP_AVFOUNDATION)
        if cap.isOpened():
            return cap
        cap.release()

    return cv2.VideoCapture(camera_index)

def list_available_cameras(max_probe: int = 6) -> list[tuple[int, str]]:
    """
    Enumerate working video capture devices on Linux, Windows, and macOS.

    Returns:
        A list of `(device_index, display_label)` tuples.
    """
    cameras: list[tuple[int, str]] = []

    if sys.platform.startswith("linux"):
        for node in sorted(glob.glob("/sys/class/video4linux/video*")):
            base = os.path.basename(node)
            try:
                idx = int(base.replace("video", ""))
            except ValueError:
                continue

            # Skip odd-numbered metadata-only V4L2 nodes when an even sibling exists
            if idx % 2 == 1 and os.path.exists(f"/sys/class/video4linux/video{idx - 1}"):
                continue

            dev_name = f"Camera {idx}"
            name_file = os.path.join(node, "name")
            if os.path.exists(name_file):
                try:
                    with open(name_file, "r", encoding="utf-8") as f:
                        dev_name = f.read().strip()
                except Exception:
                    pass

            cap = open_camera_capture(idx)
            if cap.isOpened():
                ret, _ = cap.read()
                cap.release()
                if ret:
                    cameras.append((idx, f"/dev/video{idx} - {dev_name}"))
            else:
                cap.release()
    else:
        for idx in range(max_probe):
            cap = open_camera_capture(idx)
            if cap.isOpened():
                ret, _ = cap.read()
                cap.release()
                if ret:
                    cameras.append((idx, f"Camera {idx}"))
            else:
                cap.release()

    if not cameras:
        cameras.append((0, "Camera 0 (Default)"))

    return cameras

