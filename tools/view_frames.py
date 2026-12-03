#!/usr/bin/env python3
"""
Live viewer for VL53L9CX depth frames printed by the ESP32-S3 firmware.

Firmware line format (one line per frame, other log lines are ignored):
    #F,<frame>,<w>,<h>,<temp_c>,<w*h zones x 4 hex digits>
Each zone is the raw u16 from the sensor. UM3683 only says "2 bytes per zone, little endian";
bit fields/units are not documented. Default: value = distance in mm, 0 = invalid.
--valid-bit: treat bit 15 as valid flag and bits 14..0 as mm (old test-pattern format).
Zone (0,0) is bottom-left (UM3683), so the image is drawn with origin="lower".

Usage:
    pip install pyserial numpy matplotlib
    python tools/view_frames.py COM5                 # live from the ESP (921600 baud)
    python tools/view_frames.py COM5 --log run.txt   # live + save raw lines
    python tools/view_frames.py --replay run.txt     # replay a saved log
    python tools/view_frames.py COM5 --3d            # 3D point cloud next to the heat map

Close the serial monitor (idf.py monitor) first: only one program can open the port.
"""
import argparse
import queue
import sys
import threading
import time

import numpy as np
import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation

# VL53L9CX field of view (datasheet: 55 x 42 deg) – only used for the 3D view
FOV_H_DEG = 55.0
FOV_V_DEG = 42.0


def parse_line(line: str):
    """Return dict(frame, w, h, temp, raw[h, w] uint16) or None."""
    i = line.find("#F,")
    if i < 0:
        return None
    parts = line[i + 3:].strip().split(",")
    if len(parts) != 5:
        return None
    try:
        frame, w, h, temp = (int(x) for x in parts[:4])
        data = bytes.fromhex(parts[4])
    except ValueError:
        return None
    if len(data) != w * h * 2:
        return None
    # big-endian here because the firmware writes each u16 as 4 hex digits, MSB first
    raw = np.frombuffer(data, dtype=">u2").astype(np.uint16).reshape(h, w)
    return {"frame": frame, "w": w, "h": h, "temp": temp, "raw": raw}


def decode(raw: np.ndarray, valid_bit: bool, max_mm: float):
    """raw u16 -> float mm with NaN for invalid zones."""
    if not valid_bit:
        mm = (raw & 0x7FFF).astype(np.float32)   # bit 15 = long-range flag, not distance
    else:
        valid = (raw & 0x8000) != 0
        mm = (raw & 0x7FFF).astype(np.float32)
        mm[~valid] = np.nan
    mm[(mm <= 0) | (mm > max_mm)] = np.nan
    return mm


NORDIC_VID = 0x1915                       # PPK2 shows up as a serial port too
ESP_VIDS = {0x303A: "Espressif USB-Serial/JTAG", 0x10C4: "CP210x", 0x1A86: "CH34x", 0x0403: "FTDI"}


def list_ports():
    from serial.tools import list_ports as lp
    for p in lp.comports():
        kind = "PPK2 (Nordic) - not the ESP!" if p.vid == NORDIC_VID else ESP_VIDS.get(p.vid, "")
        vidpid = f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "----:----"
        print(f"  {p.device:10s} {vidpid}  {p.description}  {kind}")


def find_esp_port():
    from serial.tools import list_ports as lp
    cands = [p for p in lp.comports() if p.vid in ESP_VIDS]
    if len(cands) == 1:
        return cands[0].device
    print("Could not pick the ESP port automatically. Available ports:")
    list_ports()
    sys.exit(1)


def serial_reader(port, baud, out_q, log_file, stop, reset=False):
    """Read lines; survive ESP resets (native USB port disappears and comes back)."""
    import serial  # pyserial
    waiting = False
    while not stop.is_set():
        try:
            ser = serial.Serial(port, baud, timeout=1)
        except serial.SerialException as e:
            if not waiting:
                print(f"[viewer] waiting for {port} ({e.__class__.__name__}) ...")
                waiting = True
            time.sleep(0.5)
            continue
        if waiting:
            print(f"[viewer] {port} connected")
            waiting = False
        if reset:                                  # esptool-style reset via RTS (EN)
            reset = False
            print("[viewer] resetting ESP ...")
            ser.dtr = False
            ser.rts = True
            time.sleep(0.1)
            ser.rts = False
        buf = b""
        try:
            with ser:
                ser.reset_input_buffer()
                while not stop.is_set():
                    buf += ser.read(ser.in_waiting or 1)
                    while b"\n" in buf:
                        line, buf = buf.split(b"\n", 1)
                        text = line.decode("ascii", errors="replace")
                        if log_file:
                            log_file.write(text + "\n")
                            log_file.flush()
                        f = parse_line(text)
                        if f:
                            out_q.put(f)
                        elif text.strip():
                            print(text.rstrip())      # pass ESP logs through to the terminal
        except (serial.SerialException, OSError) as e:
            print(f"[viewer] {port} lost ({e.__class__.__name__}), reconnecting ...")
            waiting = True
            time.sleep(0.5)


def replay_reader(path, out_q, stop, fps):
    with open(path, encoding="ascii", errors="replace") as fh:
        for text in fh:
            if stop.is_set():
                return
            f = parse_line(text)
            if f:
                out_q.put(f)
                time.sleep(1.0 / fps)


def zone_rays(w, h):
    """Unit direction vectors per zone, simple pinhole-like angular grid."""
    ax = np.radians(np.linspace(-FOV_H_DEG / 2, FOV_H_DEG / 2, w))
    ay = np.radians(np.linspace(FOV_V_DEG / 2, -FOV_V_DEG / 2, h))
    tx, ty = np.meshgrid(np.tan(ax), np.tan(ay))
    d = np.stack([tx, ty, np.ones_like(tx)], axis=-1)
    return d / np.linalg.norm(d, axis=-1, keepdims=True)


def main():
    ap = argparse.ArgumentParser(description="VL53L9CX depth frame viewer")
    ap.add_argument("port", nargs="?", help="serial port (COM5, /dev/ttyUSB0) or \"auto\"")
    ap.add_argument("--list", action="store_true", help="list serial ports and exit")
    ap.add_argument("--reset", action="store_true", help="reset the ESP after opening the port")
    ap.add_argument("--baud", type=int, default=921600)
    ap.add_argument("--replay", help="replay a saved log file instead of a serial port")
    ap.add_argument("--fps", type=float, default=1.0, help="replay speed")
    ap.add_argument("--log", help="save all received lines to this file")
    ap.add_argument("--valid-bit", action="store_true",
                    help="bit 15 = valid flag, bits 14..0 = mm (default: plain u16 = mm)")
    ap.add_argument("--flip", action="store_true",
                    help="draw row 0 at the top instead of the bottom")
    ap.add_argument("--max-mm", type=float, default=10000, help="clip distances above this")
    ap.add_argument("--vmin", type=float, default=None, help="colour scale min (mm)")
    ap.add_argument("--vmax", type=float, default=None, help="colour scale max (mm)")
    ap.add_argument("--3d", dest="three_d", action="store_true", help="also show a 3D point cloud")
    args = ap.parse_args()
    if args.list:
        list_ports()
        return 0
    if not args.port and not args.replay:
        ap.error("give a serial port, auto, or --replay FILE")
    if args.port and args.port.lower() == "auto":
        args.port = find_esp_port()
        print(f"Using ESP port {args.port}")

    q = queue.Queue()
    stop = threading.Event()
    log_file = open(args.log, "w", encoding="ascii") if args.log else None
    if args.replay:
        t = threading.Thread(target=replay_reader, args=(args.replay, q, stop, args.fps), daemon=True)
    else:
        t = threading.Thread(target=serial_reader, args=(args.port, args.baud, q, log_file, stop, args.reset),
                             daemon=True)
    t.start()

    fig = plt.figure(figsize=(12 if args.three_d else 8, 6))
    ax_img = fig.add_subplot(1, 2 if args.three_d else 1, 1)
    ax_3d = fig.add_subplot(1, 2, 2, projection="3d") if args.three_d else None
    cmap = plt.get_cmap("turbo").copy()
    cmap.set_bad("black")                         # invalid zones
    img = None
    cbar = None
    state = {"last": None, "rays": None, "t_last": None}

    def update(_):
        nonlocal img, cbar
        f = None
        while not q.empty():                      # always show the newest frame
            f = q.get_nowait()
        if f is None:
            return []
        mm = decode(f["raw"], args.valid_bit, args.max_mm)
        state["last"] = (f, mm)
        if img is None or img.get_array().shape != mm.shape:
            ax_img.clear()
            img = ax_img.imshow(mm, cmap=cmap, interpolation="nearest",
                                origin="upper" if args.flip else "lower",
                                vmin=args.vmin, vmax=args.vmax)
            cbar = fig.colorbar(img, ax=ax_img, label="distance [mm] (raw u16)")
            ax_img.set_xlabel("zone x")
            ax_img.set_ylabel("zone y")
        img.set_data(mm)
        if args.vmin is None or args.vmax is None:
            finite = mm[np.isfinite(mm)]
            if finite.size:
                lo, hi = np.percentile(finite, [2, 98])
                img.set_clim(args.vmin if args.vmin is not None else lo,
                             args.vmax if args.vmax is not None else max(hi, lo + 1))
        n_valid = int(np.isfinite(mm).sum())
        now = time.time()
        dt = "" if state["t_last"] is None else f"  dt={now - state['t_last']:.2f}s"
        state["t_last"] = now
        med = np.nanmedian(mm) if n_valid else float("nan")
        ax_img.set_title(f"frame {f['frame']}  {f['w']}x{f['h']}  T={f['temp']}°C\n"
                         f"valid {n_valid}/{mm.size}  median {med:.0f} mm{dt}", fontsize=10)

        if ax_3d is not None:
            if state["rays"] is None or state["rays"].shape[:2] != mm.shape:
                state["rays"] = zone_rays(f["w"], f["h"])
            pts = state["rays"] * mm[..., None]           # radial distance along each ray
            ok = np.isfinite(mm)
            ax_3d.clear()
            ax_3d.scatter(pts[ok, 0], pts[ok, 2], pts[ok, 1], c=mm[ok], cmap=cmap, s=4)
            ax_3d.set_xlabel("x [mm]")
            ax_3d.set_ylabel("z (depth) [mm]")
            ax_3d.set_zlabel("y [mm]")
        return []

    def fmt(x, y):                                       # hover readout
        if state["last"] is None:
            return ""
        f, mm = state["last"]
        c, r = int(round(x)), int(round(y))
        if 0 <= r < mm.shape[0] and 0 <= c < mm.shape[1]:
            return f"zone ({c},{r})  raw=0x{f['raw'][r, c]:04x}  value={mm[r, c]:.0f}"
        return ""

    ax_img.format_coord = fmt
    _anim = FuncAnimation(fig, update, interval=100, cache_frame_data=False)
    try:
        plt.show()
    finally:
        stop.set()
        if log_file:
            log_file.close()


if __name__ == "__main__":
    sys.exit(main())
