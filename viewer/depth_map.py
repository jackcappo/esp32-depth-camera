"""Full-quality depth map, worked out on the ESP32 in about 5 s.

    python depth_map.py         live view; Space takes the photo, then the map appears. Click it to read distances
"""
import argparse
import os
import time
import numpy as np

NEAR = 6                                           # cm
LIMIT = 30                                         # cm; beyond this the stock lens cannot tell distances apart
ERROR = .5, .11                                    # 1/m, or share of 1/distance if larger: 80 % range on banknotes
INSIDE = .0071                                     # m, optical center behind the lens front
to_cm = lambda D: (1 / D - INSIDE) * 100
W, H, BAR = 640, 461, 70                           # size of each picture on screen


def enlarge(r, y, x, near=.06):
    """Distance at photo rows y and columns x, and where it is known. The patches around each pixel vote on which side
    of a step it lies; only those that agree are blended. Plain blending would draw steps as ramps."""
    ys, xs, z, on = r["ys"], r["xs"], r["filled"], r["where"].astype(float)
    pitch = ys[1] - ys[0]
    r0, c0 = (np.round((a - b[0]) / pitch).astype(int) for a, b in ((y, ys), (x, xs)))
    V, V2 = [], []
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            i, j = r0 + dy, c0 + dx
            at = np.ix_(np.clip(i, 0, len(ys) - 1), np.clip(j, 0, len(xs) - 1))
            inside = np.outer((i >= 0) & (i < len(ys)), (j >= 0) & (j < len(xs)))
            close = np.exp(-2 * np.add.outer((ys[0] + i * pitch - y) ** 2, (xs[0] + j * pitch - x) ** 2) / pitch ** 2)
            V.append(z[at])
            V2.append((close * inside, on[at]))
    V, close, known = np.array(V), np.array([a for a, _ in V2]), np.array([b for _, b in V2])
    sure = (close * known).sum(0) / close.sum(0) > .5
    w = close * known
    order = V.argsort(0)
    half = np.take_along_axis(w, order, 0).cumsum(0)
    middle = np.take_along_axis(V, np.take_along_axis(order, (half >= half[-1] / 2).argmax(0)[None], 0), 0)
    w = w * (np.abs(V - middle) < near * middle) + 1e-12
    return (V * w).sum(0) / w.sum(0), sure


def picture(img, r):
    """Photo beside the distance map. Faded areas had too little detail to measure."""
    from matplotlib import colormaps
    from PIL import Image, ImageDraw, ImageFont
    h, w, _ = img.shape
    cmap = colormaps["turbo_r"]
    lo, hi = np.log(NEAR), np.log(LIMIT)
    colour = lambda cm: cmap(np.clip((np.log(cm) - lo) / (hi - lo), 0, 1))[..., :3]
    a = np.clip(img / np.maximum(np.quantile(img, .97, axis=(0, 1)), .05), 0, 1) ** (1 / 2.2)
    grey = np.repeat(a.mean(2, keepdims=True), 3, 2)

    z, sure = enlarge(r, np.arange(1, h, 2), np.arange(1, w, 2))
    z, sure = (a.repeat(2, 0).repeat(2, 1) for a in (z, sure[..., None]))
    m = np.where(z[..., None] > LIMIT, (.45, .35, .75), colour(z)) * (.45 + .55 * grey) * sure + (1 - sure) * (.25 + .3 * grey)
    out = Image.new("RGB", (2 * W + BAR, H), "white")
    for i, p in enumerate((a, m)):
        out.paste(Image.fromarray((np.clip(p, 0, 1) * 255).astype("u1")).resize((W, H)), (i * W, 0))
    ramp = colour(np.exp(np.linspace(lo, hi, H - 40)))[:, None].repeat(20, 1)
    out.paste(Image.fromarray((ramp * 255).astype("u1")), (2 * W + 4, 0))
    d = ImageDraw.Draw(out)
    font = ImageFont.load_default(15)
    d.rectangle([2 * W + 4, H - 40, 2 * W + 23, H], fill=(115, 89, 191))
    d.text((2 * W + 28, H - 28), f"{LIMIT}+", fill="black", font=font)
    for cm in (7, 10, 15, 20, 25):
        d.text((2 * W + 28, (np.log(cm) - lo) / (hi - lo) * (H - 40) - 9), f"{cm} cm", fill="black", font=font)
    return out


def reading(r, px, py):
    """cm at a point of the picture, or None if there is too little detail."""
    x, y = (px % W) * 800 / W, py * 576 / H
    i, j = abs(r["ys"] - y).argmin(), abs(r["xs"] - x).argmin()
    near = (slice(max(i - 1, 0), i + 2), slice(max(j - 1, 0), j + 2))
    ok = r["where"][near]
    return float(np.median(r["filled"][near][ok])) if ok.sum() >= 3 else None


def describe(cm):
    if cm is None:
        return "Not enough detail there to measure"
    D = 1 / (cm / 100 + INSIDE)
    e = max(ERROR[0], ERROR[1] * D)
    lo, hi = to_cm(D + e), to_cm(max(D - e, .5))
    if cm > LIMIT:
        return f"Far: {LIMIT} cm or more, cannot tell further"
    return f"About {cm:.0f} cm (likely {lo:.0f} to {hi:.0f})"


def reader(r, photo, log="photos/real_distances.csv"):
    """Click handler and recorder of (photo, x, y, measured, real)."""
    def read(px, py):
        return "" if px >= 2 * W else describe(reading(r, px, py))

    def record(px, py, real):
        cm = reading(r, px, py)
        new = not os.path.exists(log)
        with open(log, "a") as f:
            if new:
                f.write("photo,x,y,measured_cm,real_cm\n")
            f.write(f"{photo},{(px % W) * 800 / W:.0f},{py * 576 / H:.0f},{'' if cm is None else round(cm, 1)},{real}\n")
        print(f"recorded: real {real} cm, map {describe(cm)}", flush=True)
        return f"Saved: real {real:g} cm, map said {'nothing' if cm is None else f'{cm:.0f} cm'}"
    return read, record


def board_result(result, small):
    """The ESP32's answer in the form depth_map returns, and its small photo at full size."""
    from PIL import Image
    r = dict(filled=result["cm"], where=result["valid"] > 0, ys=np.arange(34) * 16 + 24., xs=np.arange(48) * 16 + 24.)
    return r, np.asarray(Image.fromarray(small).resize((800, 576), Image.BICUBIC)) / 255


def live_board(port=None):
    from esp_camera import EspCamera
    from live_view import LiveView
    with EspCamera(port) as cam:
        win = LiveView(cam, half=240)
        while True:
            win.aim("Point the camera at your scene", "Objects 7 to 40 cm away, with texture, work best.")
            win.text.config(text="The ESP32 is working out the distances (about 6 s)...")
            win.note.config(text="Keep everything still for the first 2 seconds", fg="red")
            answer = win._camera(lambda: cam.depth())
            if answer is None:
                continue
            result, small, _ = answer
            r, img = board_result(result, small)
            name = time.strftime("photos/board_%Y%m%d_%H%M%S")
            np.savez_compressed(name + ".npz", small=small, **{k: result[k] for k in result.dtype.names})
            pic = picture(img, r)
            pic.save(name + ".png")
            print("saved", name + ".png", "worked out on the ESP32 in %.1f s" % (result["ms"].sum() / 1000), flush=True)
            win.result(pic, "Made by the ESP32. Near = red, far = blue, purple = 30 cm or more, grey = could not tell",
                       *reader(r, name + ".npz"))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="found by itself if left out")
    os.makedirs("photos", exist_ok=True)
    live_board(ap.parse_args().port)
