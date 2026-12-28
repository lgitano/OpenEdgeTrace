"""
V4L2 camera discovery utilities for OpenEdgeTrace.
"""

import os
import glob
import cv2


def list_available_cameras() -> list[tuple[int, str]]:
    """
    Enumerate working V4L2 video capture devices under Linux.

    Returns:
        A list of `(device_index, display_label)` tuples.
    """
    cameras: list[tuple[int, str]] = []
    sys_nodes = sorted(glob.glob("/sys/class/video4linux/video*"))

    for node in sys_nodes:
        base = os.path.basename(node)
        try:
            idx = int(base.replace("video", ""))
        except ValueError:
            continue

        name_file = os.path.join(node, "name")
        dev_name = f"Camera {idx}"
        if os.path.exists(name_file):
            try:
                with open(name_file, "r", encoding="utf-8") as f:
                    dev_name = f.read().strip()
            except Exception:
                pass

        # Quick check if OpenCV can actually capture frames from this index
        cap = cv2.VideoCapture(idx, cv2.CAP_V4L2)
        if cap.isOpened():
            ret, _ = cap.read()
            cap.release()
            if ret:
                cameras.append((idx, f"/dev/video{idx} - {dev_name}"))
        else:
            cap.release()

    if not cameras:
        cameras.append((0, "/dev/video0 (Default)"))

    return cameras

