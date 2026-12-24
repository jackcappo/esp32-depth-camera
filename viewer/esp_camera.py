"""Take locked-exposure RAW photos from the ESP32-CAM over USB.

    python esp_camera.py info
    python esp_camera.py shot photo.npz --frames 16 --exposure 150
"""
import argparse
import time
import zlib
import numpy as np
import serial
from serial.tools import list_ports
from PIL import Image
from scipy.ndimage import shift

CHUNK = 49152
GRID = 34, 48                                  # rows and columns of patches in the ESP32's depth map
DEPTH_RESULT = np.dtype([("cm", "f4", GRID), ("valid", "u1", GRID), ("single", "f4", GRID), ("sd", "f4", GRID),
                         ("ok", "u1", GRID), ("stripes", "f4", 3), ("memory", "u4"), ("ms", "u4", 3)])


def find_port():
    """The USB serial adapter the board sits on."""
    ports = [p for p in list_ports.comports() if p.vid in (0x1A86, 0x10C4, 0x0403)]      # CH340, CP210x, FTDI
    if len(ports) != 1:
        raise SystemExit(f"Found {len(ports)} USB serial adapters, need 1. Close other programs and check the cable, "
                         "or name the port: --port COM7")
    return ports[0].device


class EspCamera:
    def __init__(self, port=None, baud=2000000):
        self.port, self.baud = port or find_port(), baud
        self.s, self.settings = None, {}
        self.reconnect()

    def reconnect(self):
        """Open the link (again), restarting a silent board, and restore the settings."""
        if self.s:
            self.s.close()
        self.s = serial.Serial()
        self.s.port, self.s.baudrate, self.s.timeout = self.port, self.baud, 1
        self.s.write_timeout = 2
        self.s.dtr = self.s.rts = False       # these lines reset the board
        self.s.open()
        self.s.set_buffer_size(rx_size=1 << 17)      # room for a few live maps while the PC is drawing
        time.sleep(.3)
        for attempt in range(6):              # also covers a board that is still booting
            if attempt == 2:                  # silent: restart it
                self.s.rts = True
                time.sleep(.1)
                self.s.rts = False
            try:
                self.s.reset_input_buffer()
                self.info = self.ask("INFO", 1.5)
                for name, value in list(self.settings.items()):
                    self.set(name, value)
                return
            except (TimeoutError, RuntimeError):
                pass
        self.s.close()
        raise TimeoutError("the ESP32-CAM does not answer. Check that it is pushed firmly into its "
                           "USB base and that the cable is in")

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.s.close()

    def ask(self, cmd, timeout=5):
        self.s.write((cmd + "\n").encode())
        return self._wait("#" + cmd.split()[0], timeout)

    def _wait(self, prefix, timeout):
        end = time.time() + timeout
        while time.time() < end:
            line = self.s.readline().decode("ascii", "replace").strip()
            if line.startswith("#ERR"):
                raise RuntimeError(line)
            if line.startswith(prefix):
                return line
        raise TimeoutError(prefix)

    def _chunk(self, off, n):
        """One piece of a photo, requested again if bytes were lost on the way."""
        self.s.timeout = .8
        try:
            for _ in range(20):
                self.s.write(f"G {off} {n}\n".encode())
                d = self.s.read(n + 4)
                if len(d) == n + 4 and zlib.crc32(d[:n]) == int.from_bytes(d[n:], "little"):
                    return d[:n]
                self.resent += 1
                time.sleep(.05)
                self.s.reset_input_buffer()
        finally:
            self.s.timeout = 1
        raise IOError("the USB link keeps corrupting data; try another cable or port")

    def set(self, name, value):
        r = self.ask(f"SET {name} {value}")
        if not r.endswith("-> 0"):
            raise RuntimeError(r)
        self.settings[name] = value

    def stat(self):
        """(p95, mean, clipped fraction) of one frame, each an RGB triple. About 4 s."""
        v = np.array(self.ask("STAT", 40).split()[1:], float).reshape(4, 3)
        rgb = np.stack([v[3], (v[1] + v[2]) / 2, v[0]])
        return rgb[:, 0], rgb[:, 1], rgb[:, 2]

    def auto_expose(self, target=.75):
        """Pick the exposure that puts the brightest channel near `target`."""
        exp = 100
        for _ in range(6):
            self.set("exposure", exp)
            p95, _, _ = self.stat()
            print(f"  exposure {exp}: p95 RGB {p95.round(2)}", flush=True)
            top = p95.max()
            if abs(top - target) < .1:
                break
            exp = int(np.clip(exp * (.3 if top > .97 else target / max(top, .02)), 1, 1200))
        return exp

    def view(self):
        """Quick preview, (144, 200, 3) uint8, linear."""
        w, h, _, size = map(int, self.ask("VIEW", 40).split()[1:5])
        self._wait("#BAND", 15)
        self.resent = 0
        buf = b"".join(self._chunk(o, min(CHUNK, size - o)) for o in range(0, size, CHUNK))
        self.s.write(b"N\n")
        return np.frombuffer(buf, "u1").reshape(h, w, 3)

    def raw(self, frames=16):
        """Mean Bayer mosaic scaled to 0..1, (1152, 1600). Rows alternate BGBG / GRGR."""
        head = self.ask(f"CAP {frames}", 40).split()
        w, h, n, size = map(int, head[1:5])
        buf = bytearray()
        self.resent = 0
        while len(buf) < size:
            length = int(self._wait("#BAND", 20 + 3 * frames).split()[2])
            for off in range(0, length, CHUNK):
                buf += self._chunk(off, min(CHUNK, length - off))
            self.s.write(b"N\n")
        a = np.frombuffer(bytes(buf), "u1" if n == 1 else "<u2").reshape(h, w)
        return (a / (n * 255)).astype(np.float32)

    def depth(self, raw=False, send=None):
        """Distances worked out by the ESP32 itself: (result, preview of that frame, raw frame or None).
        See depth_result in firmware/lib/depth/depth.h. send: a raw frame to use in place of the camera's."""
        if send is not None:
            self.s.write(b"DEPTH sent\n")
            self._feed(send)
            self.board = self._wait("#DEPTH", 180)
        else:
            self.board = self.ask("DEPTH raw" if raw else "DEPTH", 180)
        self.resent, parts = 0, []
        for size in map(int, self.board.split()[1:4]):
            if size:
                self._wait("#BAND", 15)
                parts.append(b"".join(self._chunk(o, min(CHUNK, size - o)) for o in range(0, size, CHUNK)))
                self.s.write(b"N\n")
        return (np.frombuffer(parts[0], DEPTH_RESULT)[0], np.frombuffer(parts[1], "u1").reshape(144, 200, 3),
                np.frombuffer(parts[2], "u1").reshape(1152, 1600) if raw else None)

    def look(self, area=None, send=None, show=False):
        """Quick distance of the surface in the middle of `area` (x, y, width, height in the 800 x 576 photo; None: the
        middle). Returns a dict; found: 1 usable, 0 too little detail, 2 beyond the last distance it can tell.
        show: returns (dict, preview of that frame). send, a raw frame: returns (dict, depth_result with the live map)."""
        numbers = "" if area is None else " " + " ".join(str(int(v)) for v in area)
        if send is None:
            line = self.ask(("LOOK show" if show else "LOOK") + numbers, 20)
        else:
            self.s.write(f"LOOK sent{numbers}\n".encode())
            self._feed(send)
            line = self._wait("#LOOK", 20)
        r = self._reading(line)
        if not show and send is None:
            return r
        size = int(self._wait("#BAND", 15).split()[2])
        self.resent = 0
        buf = b"".join(self._chunk(o, min(CHUNK, size - o)) for o in range(0, size, CHUNK))
        self.s.write(b"N\n")
        return r, np.frombuffer(buf, DEPTH_RESULT)[0] if send is not None else np.frombuffer(buf, "u1").reshape(144, 200, 3)

    def watch(self, area=None):
        """Endless readings, about 1.3 s apart. Close the generator, or leave the loop, to stop."""
        numbers = "" if area is None else " " + " ".join(str(int(v)) for v in area)
        self.s.write(f"WATCH{numbers}\n".encode())
        try:
            while True:
                yield self._reading(self._wait("#WATCH", 20))
        finally:
            self._stop()

    def live(self, area=(0, 0, 800, 576)):
        """Endless (reading, map in cm with NaN where it could not tell (34, 48), green picture (144, 200)).
        Close the generator to stop. Damaged ones are skipped."""
        size = 34 * 48 * 2 + 200 * 144
        self.s.write(("LIVE " + " ".join(str(int(v)) for v in area) + "\n").encode())
        try:
            while True:
                r = self._reading(self._wait("#LIVE", 20))
                d = self.s.read(size + 4)
                if len(d) != size + 4 or zlib.crc32(d[:size]) != int.from_bytes(d[size:], "little"):
                    self.damaged = getattr(self, "damaged", 0) + 1
                    self.s.reset_input_buffer()
                    continue
                cm = np.frombuffer(d, "<u2", 34 * 48).reshape(34, 48) / 100
                yield r, np.where(cm > 0, cm, np.nan), np.frombuffer(d, "u1", 200 * 144, 34 * 48 * 2).reshape(144, 200)
        finally:
            self._stop()

    def _stop(self):
        """Ends WATCH or LIVE. The board answers INFO once it has finished its last reading."""
        end = time.time() + 8
        self.s.write(b"INFO\n")
        while time.time() < end:
            if b"#INFO" in self.s.readline():         # may follow picture bytes without a new line
                return
        raise TimeoutError("the board did not stop")

    @staticmethod
    def _reading(line):
        v = line.split()[1:]
        return dict(found=int(v[0]), cm=float(v[1]), plus_minus=float(v[2]), tilt_x=float(v[3]), tilt_y=float(v[4]),
                    share=float(v[5]), area=tuple(map(int, v[6:10])), ms_wait=int(v[10]), ms_work=int(v[11]),
                    parts=v[12], exposure=int(v[13].split("=")[1]))

    def load(self, raw):
        """Give the board one raw frame that it then uses for every send=...; None: back to the camera."""
        if raw is None:
            self.ask("UNLOAD")
            return
        self.ask("UNLOAD")
        self.s.write(b"LOAD\n")
        self._feed(raw)
        self._wait("#LOAD", 20)

    def _feed(self, send):
        if self._wait("#SEND", 20).endswith("kept"):
            return
        data = np.asarray(send, "u1").tobytes()
        for k in range(0, len(data), 4096):
            self.s.write(data[k:k + 4096])
            if self.s.read(1) != b"+":
                raise TimeoutError("the board stopped accepting the photo")

    def shot(self, frames=16):
        """Linear RGB, (576, 800, 3)."""
        return bin_bayer(self.raw(frames))


def bin_bayer(m):
    """One RGB pixel per 2x2 Bayer cell. No colour interpolation, so no colour mixing.

    Within a cell blue sits a quarter pixel up-left of centre and red a quarter pixel
    down-right. Both are moved to the centre: an uncorrected offset would look like depth."""
    b, g1, g2, r = m[::2, ::2], m[::2, 1::2], m[1::2, ::2], m[1::2, 1::2]
    r = shift(r, .25, order=3, mode="nearest")
    b = shift(b, -.25, order=3, mode="nearest")
    return np.stack([r, (g1 + g2) / 2, b], -1).astype(np.float32)


def save_preview(img, path):
    Image.fromarray((np.clip(img, 0, 1) ** (1 / 2.2) * 255).astype(np.uint8)).save(path)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("action", choices=["info", "shot"])
    ap.add_argument("out", nargs="?", default="photo.npz")
    ap.add_argument("--port", help="found by itself if left out")
    ap.add_argument("--frames", type=int, default=16)
    ap.add_argument("--exposure", type=int, default=0, help="0 = choose automatically")
    ap.add_argument("--gain", type=int, default=0)
    a = ap.parse_args()
    with EspCamera(a.port) as cam:
        print(cam.info)
        if a.action == "shot":
            cam.set("gain", a.gain)
            if a.exposure:
                cam.set("exposure", a.exposure)
            else:
                a.exposure = cam.auto_expose()
            img = cam.shot(a.frames)
            np.savez_compressed(a.out, img=img, exposure=a.exposure, gain=a.gain, frames=a.frames)
            save_preview(img, a.out.replace(".npz", ".png"))
            print("saved", a.out, "mean RGB", img.mean((0, 1)).round(3), "max", img.max((0, 1)).round(3))
