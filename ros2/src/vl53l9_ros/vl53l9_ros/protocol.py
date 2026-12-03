"""Parsing and projection for the VL53L9 ESP32-S3 serial stream (no ROS imports).

Firmware line formats (other log lines are ignored):
    #F,<frame>,<w>,<h>,<temp_c>,<w*h zones x 4 hex digits, MSB first>
        bits 14..0 = raw radial distance in mm (0 = no target), bit 15 = long-range flag
        (STEP4/5 target, 0 = STEPC). Older firmware strips bit 15 (flag always False).
    #A,<frame>,<w>,<h>,<w*h x 4 hex digits>   amplitude plane (optional, before its #F)
    #C,<2332 bytes x 2 hex digits>            OTP calibration data (TN1641), once per boot
Zone (0, 0) is the bottom-left zone as seen from the sensor (UM3683); all planes are in
this raw sensor order (row-major).
"""
from dataclasses import dataclass, field
from typing import Optional

CALIB_DATA_SIZE = 2332

import numpy as np


@dataclass
class Frame:
    frame: int
    width: int
    height: int
    temp_c: int
    mm: np.ndarray  # (height, width) uint16, row 0 = bottom row, bit 15 masked off
    long_flag: np.ndarray = field(default=None)  # (height, width) bool, bit 15 of the raw value

    def __post_init__(self):
        if self.long_flag is None:
            self.long_flag = np.zeros(self.mm.shape, dtype=bool)


@dataclass
class Amplitude:
    frame: int
    width: int
    height: int
    amp: np.ndarray  # (height, width) uint16, sensor order like Frame.mm


def parse_calib_line(line: str) -> Optional[bytes]:
    """'#C,<hex>' -> the 2332 raw OTP calibration bytes, else None."""
    i = line.find('#C,')
    if i < 0:
        return None
    try:
        data = bytes.fromhex(line[i + 3:].strip())
    except ValueError:
        return None
    return data if len(data) == CALIB_DATA_SIZE else None


def parse_amp_line(line: str) -> Optional[Amplitude]:
    i = line.find('#A,')
    if i < 0:
        return None
    parts = line[i + 3:].strip().split(',')
    if len(parts) != 4:
        return None
    try:
        frame, w, h = (int(x) for x in parts[:3])
        data = bytes.fromhex(parts[3])
    except ValueError:
        return None
    if w <= 0 or h <= 0 or len(data) != w * h * 2:
        return None
    amp = np.frombuffer(data, dtype='>u2').astype(np.uint16).reshape(h, w)
    return Amplitude(frame, w, h, amp)


def parse_line(line: str) -> Optional[Frame]:
    i = line.find('#F,')
    if i < 0:
        return None
    parts = line[i + 3:].strip().split(',')
    if len(parts) != 5:
        return None
    try:
        frame, w, h, temp = (int(x) for x in parts[:4])
        data = bytes.fromhex(parts[4])
    except ValueError:
        return None
    if w <= 0 or h <= 0 or len(data) != w * h * 2:
        return None
    raw = np.frombuffer(data, dtype='>u2').astype(np.uint16).reshape(h, w)
    return Frame(frame, w, h, temp, raw & 0x7FFF, (raw >> 15).astype(bool))


def zone_rays(width: int, height: int, fov_h_deg: float, fov_v_deg: float,
              radial: bool = True) -> np.ndarray:
    """Per-zone direction vectors in the ROS optical frame (x right, y down, z forward).

    Output is (height, width, 3) in image order (row 0 = TOP row), so it matches
    the frame after flipping the sensor's bottom-up rows.
    radial=True: unit vectors, distance is measured along the ray.
    radial=False: z = 1, distance is the perpendicular depth.
    """
    ax = (np.arange(width) + 0.5) / width - 0.5         # -0.5 .. 0.5, left -> right
    ay = (np.arange(height) + 0.5) / height - 0.5       # -0.5 .. 0.5, top -> bottom
    tx = np.tan(ax * np.radians(fov_h_deg))
    ty = np.tan(ay * np.radians(fov_v_deg))
    gx, gy = np.meshgrid(tx, ty)
    d = np.stack([gx, gy, np.ones_like(gx)], axis=-1)
    if radial:
        d /= np.linalg.norm(d, axis=-1, keepdims=True)
    return d.astype(np.float32)


def to_image_order(mm: np.ndarray, flip_vertical: bool, flip_horizontal: bool) -> np.ndarray:
    """Sensor order (row 0 bottom) -> image order (row 0 top)."""
    out = mm[::-1, :] if flip_vertical else mm
    if flip_horizontal:
        out = out[:, ::-1]
    return np.ascontiguousarray(out)


def project(mm_img: np.ndarray, rays: np.ndarray, min_m: float, max_m: float):
    """Return (xyz (h, w, 3) float32 with NaN for invalid zones, range_m (h, w) float32)."""
    r = mm_img.astype(np.float32) * 1e-3
    r[(r <= 0) | (r < min_m) | (r > max_m)] = np.nan
    return rays * r[..., None], r
