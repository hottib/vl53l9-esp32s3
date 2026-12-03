"""VL53L9 OTP offset calibration (ST TN1641 "Calibration" block), host side, no ROS imports.

ST's post-processing library is closed; this is our own implementation from the register
layout in TN1641 Fig. 2. The firmware dumps the 2332 OTP bytes read from 0x05CC at boot as
a "#C,<hex>" line (see protocol.parse_calib_line).

Layout (absolute register addresses, buffer index = address - 0x05CC):
  0x06EC..0x06ED  global offset, S16 little endian (mm)
  per-zone offsets: 2268 values (42 rows x 54 cols, raw sensor order = #F plane order),
  S6 two's complement (mm), packed 6-bit stream in three parts (inclusive ranges):
      part 1  0x06F0..0x0AA0  945 B = 1260 values
      part 2  0x0B28..0x0C62  315 B =  420 values
      part 3  0x0D18..0x0ED0  441 B =  588 values
  Each part is decoded separately and the values are concatenated. The bit packing is not
  documented, so both 'lsb' (little-endian bit stream, value i = bits 6i..6i+5, LSB first)
  and 'msb' (big-endian bit stream) are implemented; 'auto' takes the smoother map.

Applied on the raw radial distance (before projection):
  z_cal = z + sign * (use_global * global + use_zone * zone)   where z > 0
"""
import os
from typing import Optional

import numpy as np

CALIB_BASE = 0x05CC
CALIB_SIZE = 2332
GLOBAL_ADDR = 0x06EC
PARTS = ((0x06F0, 0x0AA0), (0x0B28, 0x0C62), (0x0D18, 0x0ED0))  # inclusive
ZONE_ROWS, ZONE_COLS = 42, 54
PACKINGS = ('lsb', 'msb')


def _part_bytes(data: bytes, part):
    a, b = part
    return np.frombuffer(data[a - CALIB_BASE:b - CALIB_BASE + 1], dtype=np.uint8)


def unpack_s6(buf: np.ndarray, packing: str) -> np.ndarray:
    """Packed 6-bit two's-complement stream -> int16 values."""
    if packing == 'lsb':
        bits = np.unpackbits(buf, bitorder='little').reshape(-1, 6)
        w = 1 << np.arange(6)
    elif packing == 'msb':
        bits = np.unpackbits(buf, bitorder='big').reshape(-1, 6)
        w = 1 << np.arange(5, -1, -1)
    else:
        raise ValueError(f'unknown packing {packing!r}')
    v = (bits.astype(np.int16) * w.astype(np.int16)).sum(axis=1).astype(np.int16)
    return np.where(v >= 32, v - 64, v).astype(np.int16)


def pack_s6(values, packing: str) -> bytes:
    """Inverse of unpack_s6 (used by the tests). len(values) * 6 must be a multiple of 8."""
    v = np.asarray(values, dtype=np.int16) & 0x3F
    if packing == 'lsb':
        bits = ((v[:, None] >> np.arange(6)) & 1).astype(np.uint8).ravel()
        return np.packbits(bits, bitorder='little').tobytes()
    if packing == 'msb':
        bits = ((v[:, None] >> np.arange(5, -1, -1)) & 1).astype(np.uint8).ravel()
        return np.packbits(bits, bitorder='big').tobytes()
    raise ValueError(f'unknown packing {packing!r}')


def decode_zone_map(data: bytes, packing: str) -> np.ndarray:
    vals = np.concatenate([unpack_s6(_part_bytes(data, p), packing) for p in PARTS])
    return vals.reshape(ZONE_ROWS, ZONE_COLS)


def roughness(m: np.ndarray) -> float:
    """Mean absolute difference between horizontal and vertical neighbours."""
    m = m.astype(np.float64)
    d = np.concatenate([np.abs(np.diff(m, axis=1)).ravel(), np.abs(np.diff(m, axis=0)).ravel()])
    return float(d.mean())


def global_offset(data: bytes) -> int:
    i = GLOBAL_ADDR - CALIB_BASE
    return int(np.frombuffer(data[i:i + 2], dtype='<i2')[0])


OPTICAL_OFFSET_ADDR = 0x0B08    # X, Y: S2.0, unit = macro-SPAD (used by the sensor itself)
RESIDUAL_OFFSET_ADDR = 0x0B0A   # X, Y: S7.1, unit = SPAD (used by radial-to-perpendicular)
LENS_CAL_ADDR = 0x0C80          # 0x0C80..0x0CA8, 41 bytes
BARCODE_ADDR, BARCODE_LEN = 0x0C6C, 20


def _s8(b):
    return b - 256 if b > 127 else b


def optical_offset(data: bytes):
    i = OPTICAL_OFFSET_ADDR - CALIB_BASE
    return _s8(data[i]), _s8(data[i + 1])


def residual_offset(data: bytes):
    """(x, y) in SPAD (S7.1 -> value / 2)."""
    i = RESIDUAL_OFFSET_ADDR - CALIB_BASE
    return _s8(data[i]) / 2.0, _s8(data[i + 1]) / 2.0


def lens_calibration(data: bytes) -> dict:
    """Lens / amplitude calibration block (TN1641 2.1, our decoding).

    35 x U8 map stored column by column (7 columns of 5 values) in sensor order (row 0 =
    bottom): on our sensor this layout correlates 0.87 with the measured amplitude
    vignetting; the row-major 5 x 7 reading only 0.57. Followed by the U8 scaler, U16
    calibration distance (mm), U16 exposure (shots) and U8 reflectance (%), little endian.
    """
    i = LENS_CAL_ADDR - CALIB_BASE
    b = data[i:i + 41]
    m = np.frombuffer(b[:35], dtype=np.uint8).reshape(7, 5).T.astype(np.float32)
    return {'map': m, 'scaler': b[35], 'distance_mm': b[36] | (b[37] << 8),
            'exposure_shots': b[38] | (b[39] << 8), 'reflectance_pct': b[40]}


def barcode(data: bytes) -> str:
    i = BARCODE_ADDR - CALIB_BASE
    return data[i:i + BARCODE_LEN].split(b'\0')[0].decode('ascii', 'replace')


def block_mean(m: np.ndarray, h: int, w: int) -> Optional[np.ndarray]:
    """(42, 54) map -> (h, w) by block averaging, None if the sizes do not divide."""
    H, W = m.shape
    if h <= 0 or w <= 0 or H % h or W % w:
        return None
    return m.reshape(h, H // h, w, W // w).astype(np.float64).mean(axis=(1, 3))


class OtpCalibration:
    """Decoded OTP offsets. Thread-unsafe; the node calls it from the reader thread."""

    def __init__(self, data: bytes, packing: str = 'auto', source: str = 'stream'):
        if len(data) != CALIB_SIZE:
            raise ValueError(f'calibration data must be {CALIB_SIZE} bytes, got {len(data)}')
        self.data = bytes(data)
        self.source = source
        self.global_mm = global_offset(self.data)
        self.maps = {p: decode_zone_map(self.data, p) for p in PACKINGS}
        self.rough = {p: roughness(m) for p, m in self.maps.items()}
        self.packing_requested = 'auto'
        self.packing = 'lsb'
        self.set_packing(packing)
        self.warning = ''

    def set_packing(self, packing: str):
        if packing not in ('auto',) + PACKINGS:
            raise ValueError(f'packing must be auto, lsb or msb, not {packing!r}')
        self.packing_requested = packing
        self.packing = (min(PACKINGS, key=lambda p: self.rough[p]) if packing == 'auto'
                        else packing)
        self._cache = {}

    @property
    def zone_map(self) -> np.ndarray:
        return self.maps[self.packing]

    def zone_for(self, h: int, w: int) -> Optional[np.ndarray]:
        """Zone map for an (h, w) frame (sensor order), None = only the global offset fits."""
        key = (h, w)
        if key not in self._cache:
            if (h, w) == (ZONE_ROWS, ZONE_COLS):
                self._cache[key] = self.zone_map.astype(np.float32)
            else:
                m = block_mean(self.zone_map, h, w)
                self._cache[key] = None if m is None else m.astype(np.float32)
        return self._cache[key]

    def apply(self, z: np.ndarray, sign: float = -1.0, use_global: bool = True,
              use_zone: bool = True) -> np.ndarray:
        """Radial distances (mm, sensor order, 0 = invalid) -> corrected float32 mm.

        Results <= 0 become 0 (invalid). Sets self.warning when the zone map does not fit.
        """
        z = np.asarray(z, dtype=np.float32)
        off = np.zeros(z.shape, dtype=np.float32)
        if use_global:
            off += float(self.global_mm)
        self.warning = ''
        if use_zone:
            zm = self.zone_for(*z.shape)
            if zm is None:
                self.warning = (f'frame {z.shape[1]}x{z.shape[0]} does not divide the '
                                f'{ZONE_COLS}x{ZONE_ROWS} zone map: global offset only')
            else:
                off += zm
        valid = z > 0
        out = np.where(valid, z + float(sign) * off, 0.0).astype(np.float32)
        out[out <= 0] = 0.0
        return out

    def summary(self) -> dict:
        m = self.zone_map
        return {
            'loaded': True,
            'source': self.source,
            'packing_requested': self.packing_requested,
            'packing': self.packing,
            'global_mm': self.global_mm,
            'zone_min_mm': int(m.min()),
            'zone_max_mm': int(m.max()),
            'zone_mean_mm': round(float(m.mean()), 3),
            'zone_std_mm': round(float(m.std()), 3),
            'roughness_lsb': round(self.rough['lsb'], 3),
            'roughness_msb': round(self.rough['msb'], 3),
            'barcode': barcode(self.data),
            'residual_offset_spad': list(residual_offset(self.data)),
            'optical_offset': list(optical_offset(self.data)),
        }


def save_calib_file(path: str, data: bytes):
    path = os.path.expanduser(path)
    os.makedirs(os.path.dirname(path) or '.', exist_ok=True)
    tmp = path + '.tmp'
    with open(tmp, 'wb') as fh:
        fh.write(data)
    os.replace(tmp, path)


def load_calib_file(path: str) -> Optional[bytes]:
    path = os.path.expanduser(path)
    try:
        with open(path, 'rb') as fh:
            data = fh.read()
    except OSError:
        return None
    return data if len(data) == CALIB_SIZE else None
