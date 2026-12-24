"""Live distance map, worked out on the ESP32.

    python live_map.py        photo and colour map side by side, about every 2 s; a smaller box refreshes every 1.3 s

Click = read the distance there (the cross), + and - = size of the box, S = save the picture and the full photo (20 s), Esc = quit
"""
import argparse
import os
import time
import numpy as np
from PIL import Image, ImageDraw, ImageTk
from depth_map import BAR, H, W, describe, enlarge, picture, reading
from esp_camera import EspCamera
from live_view import LiveView

BOXES = (224, 224), (320, 320), (480, 480), (640, 512), (800, 576)
GRID = dict(ys=np.arange(34) * 16 + 24., xs=np.arange(48) * 16 + 24.)


def box_around(spot, size):
    (x, y), (w, h) = spot, size
    return int(np.clip(x - w / 2, 0, 800 - w)), int(np.clip(y - h / 2, 0, 576 - h)), w, h


def drawing(cm, green, spot, area):
    """The picture of one answer, and its map in the form depth_map's functions take."""
    r = dict(filled=np.where(np.isfinite(cm), cm, 1.), where=np.isfinite(cm), **GRID)
    small = Image.fromarray(green).resize((800, 576), Image.BILINEAR)      # full size: picture() goes by its pixels
    pic = picture(np.repeat(np.asarray(small)[..., None] / 255, 3, 2), r)
    d = ImageDraw.Draw(pic)
    sx, sy = W / 800, H / 576
    for left in (0, W):
        x, y, w, h = area
        if (w, h) != BOXES[-1]:
            d.rectangle([left + x * sx, y * sy, left + (x + w) * sx - 1, (y + h) * sy - 1], outline="white", width=2)
        x, y = left + spot[0] * sx, spot[1] * sy
        for colour, width in (("black", 5), ("white", 2)):
            d.line([x - 14, y, x + 14, y], fill=colour, width=width)
            d.line([x, y - 14, x, y + 14], fill=colour, width=width)
    return pic, r


class LiveMap:
    def __init__(self, cam):
        self.cam, self.spot, self.size, self.pic, self.area = cam, (400, 288), len(BOXES) - 1, None, None
        self.wanted = False
        self.win = win = LiveView(cam)
        win._camera(lambda: cam.set("auto", 1))          # the ESP32 keeps the brightness right by itself
        win.root.title("Live distance map")
        win.text.config(font=("Segoe UI", 24, "bold"), text="Starting...")
        win.pic.bind("<Button-1>", self.click)
        for keys, step in ((("<plus>", "<equal>", "<KP_Add>"), 1), (("<minus>", "<KP_Subtract>"), -1)):
            for key in keys:
                win.root.bind(key, lambda e, step=step: self.resize(step))
        for key in ("s", "S"):
            win.root.bind(key, self.save)

    def click(self, e):
        if e.x < 2 * W:
            self.spot = (e.x % W) * 800 / W, e.y * 576 / H

    def resize(self, step):
        self.size = int(np.clip(self.size + step, 0, len(BOXES) - 1))

    def save(self, _):
        self.wanted = self.pic is not None

    def keep(self):
        """The picture on screen, and a full photo of the scene with its best map, to study or test with later."""
        name = time.strftime("photos/live_%Y%m%d_%H%M%S")
        self.wanted = False
        self.pic.save(name + ".png")
        self.win.note.config(fg="red", text="Saving the full photo: keep everything still (about 20 s)\n")
        answer = self.win._camera(lambda: self.cam.depth(raw=True))
        if answer:
            result, small, raw = answer
            np.savez_compressed(name + ".npz", small=small, raw=raw, **{k: result[k] for k in result.dtype.names})
            print("saved", name + ".png and .npz", flush=True)

    def maps(self):
        """Live maps until the box moves, a photo is to be saved or the camera drops out."""
        area = box_around(self.spot, BOXES[self.size])
        answers, before = self.cam.live(area), None
        try:
            while area == box_around(self.spot, BOXES[self.size]) and not self.wanted:
                answer = self.win._camera(lambda: next(answers))
                if answer is None:
                    return
                info, cm, green = answer
                spot = self.spot
                self.pic, r = self.win._background(lambda: drawing(cm, green, spot, area))
                self.win.tk_image = ImageTk.PhotoImage(self.pic)
                self.win.pic.config(image=self.win.tk_image)
                self.win.text.config(text=describe(reading(r, spot[0] * W / 800, spot[1] * H / 576)), fg="black")
                now = time.time()
                dark = info["exposure"] >= 1180 and np.quantile(green, .95) < 60
                self.win.note.config(fg="black", text="Too dark: add light.   " * dark + ("" if before is None else f"New map every {now - before:.1f} s.   ")
                                     + "Red = near, blue = far, purple = 30 cm or more, grey = can't tell\n"
                                     "Click = measure there   + / - = size of the box   S = save   ESC = quit")
                before = now
        finally:
            if not answers.gi_running:           # it is when Ctrl-C struck in the middle of an answer
                answers.close()

    def run(self):
        while True:
            if self.wanted:
                self.keep()
            self.maps()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="found by itself if left out")
    os.makedirs("photos", exist_ok=True)
    with EspCamera(ap.parse_args().port) as c:
        LiveMap(c).run()
