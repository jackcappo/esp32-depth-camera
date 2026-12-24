"""Window with the camera's picture, used by the other programs."""
import threading
import time
import tkinter as tk
import numpy as np
from PIL import Image, ImageDraw, ImageTk

SIZE = (800, 576)
FLICKER = 16.26                 # exposure lines per flicker of a lamp on 60 Hz mains


def draw(view, centre, half):
    """Preview with neutral colours, a crosshair and the box that gets measured."""
    a = view.astype(float)
    a = np.clip(a / np.maximum(np.quantile(a, .95, axis=(0, 1)), 8), 0, 1) ** (1 / 2.2)
    im = Image.fromarray((a * 255).astype("u1")).resize(SIZE, Image.BILINEAR)
    d = ImageDraw.Draw(im)
    y, x = centre
    d.rectangle([x - half, y - half, x + half, y + half], outline=(0, 255, 90), width=3)
    d.line([x - 25, y, x + 25, y], fill=(255, 60, 60), width=3)
    d.line([x, y - 25, x, y + 25], fill=(255, 60, 60), width=3)
    return im


class LiveView:
    def __init__(self, cam, centre=(300, 400), half=140):
        self.cam, self.centre, self.half, self.exposure = cam, centre, half, 98
        cam.set("exposure", self.exposure)
        self.root = tk.Tk()
        self.root.title("ESP32-CAM live view")
        self.text = tk.Label(self.root, font=("Segoe UI", 15, "bold"), pady=6)
        self.text.pack()
        self.pic = tk.Label(self.root)
        self.pic.pack()
        self.note = tk.Label(self.root, font=("Segoe UI", 11), pady=6)
        self.note.pack()
        self.go = self.quit = self.redo = False
        self.stale = 2                      # views to skip: it can take two before a new setting shows
        self.root.bind("<space>", lambda e: setattr(self, "go", True))
        for key in ("r", "R"):
            self.root.bind(key, lambda e: setattr(self, "redo", True))
        self.root.bind("<Escape>", lambda e: setattr(self, "quit", True))
        self.root.protocol("WM_DELETE_WINDOW", lambda: setattr(self, "quit", True))
        self.root.attributes("-topmost", True)
        self.root.after(1500, lambda: self.root.attributes("-topmost", False))
        self.root.focus_force()

    def _background(self, job):
        """Run a slow camera call while keeping the window alive. Raises what the job raises."""
        out = {}

        def run():
            try:
                out["value"] = job()
            except Exception as e:
                out["error"] = e
        t = threading.Thread(target=run, daemon=True)
        t.start()
        while t.is_alive():
            self.root.update()
            time.sleep(.02)
        if self.quit:
            self.close()
            raise SystemExit("Stopped.")
        if "error" in out:
            raise out["error"]
        return out["value"]

    def _camera(self, job):
        """A camera call that survives dropouts. Returns None if the link had to be restored."""
        try:
            return self._background(job)
        except (OSError, RuntimeError) as e:      # TimeoutError and serial errors are OSErrors
            print("Camera dropped out:", e, flush=True)
        while True:
            self.note.config(fg="red", text="CAMERA LOST. Push the ESP32 firmly into its USB base and check "
                                            "the cable. Reconnecting by itself...")
            try:
                self._background(self.cam.reconnect)
                self.stale = 2
                self.note.config(fg="black", text="Camera is back.")
                return None
            except (OSError, RuntimeError):
                self._background(lambda: time.sleep(1))

    def _adjust(self, view):
        """Steer brightness; True once it is right."""
        if self.stale:                      # taken before the last change took effect
            self.stale -= 1
            return False
        most, peak = np.quantile(view, (.95, .995), axis=(0, 1)).max(1) / 255
        top = max(most, min(.9 * peak, 2 * most))     # bright paper must not burn out, even if it is small
        if .6 < top < .8:
            return True
        new = int(np.clip(self.exposure * (.4 if top > .97 else .75 / max(top, .03)), 1, 1200))
        if new > 12:                        # whole lamp flickers (120 Hz), so stripes cancel out
            new = int(round(min(max(round(new / FLICKER), 1), 73) * FLICKER))
        if new == self.exposure:
            return True                     # at the limit; nothing more to do
        self.exposure = new
        self.cam.set("exposure", new)
        self.stale = 1
        return False

    def _show(self, view):
        self.tk_image = ImageTk.PhotoImage(draw(view, self.centre, self.half))
        self.pic.config(image=self.tk_image)

    def aim(self, prompt, hint, can_go_back=False):
        """Live video until Space (True) or, if allowed, R (False)."""
        back = "   R = redo previous photo" if can_go_back else ""
        self.text.config(text=prompt)
        self.go = self.redo = False
        while True:
            view = self._camera(self.cam.view)
            if view is None:
                continue
            self._show(view)
            ready = self._camera(lambda: self._adjust(view))
            dark = view.max() < 90 and self.exposure >= 1180
            self.note.config(fg="black", text=(
                "Too dark: add light" if dark else "Adjusting brightness..." if not ready else
                hint + "   SPACE = take photo" + back))
            if self.redo and can_go_back:
                return False
            self.redo = False
            if self.go and ready:
                return True

    def result(self, picture, title, on_click, on_record):
        """Show a finished picture until Space. Click a spot to read it; type its real distance
        and press Enter to record that. on_click(x, y) and on_record(x, y, cm) return a message."""
        self.tk_image = ImageTk.PhotoImage(picture)
        self.pic.config(image=self.tk_image)
        self.text.config(text=title)
        spot, typed = [], []
        tail = "\nSPACE = new photo   ESC = quit"

        def say(message):
            self.note.config(fg="black", text=message + tail)

        def ask():
            say(f"{on_click(*spot)}.   Real distance in cm: {''.join(typed) or '...'}   then ENTER to record")

        def click(e):
            spot[:] = [e.x, e.y]
            typed.clear()
            ask()

        def key(e):
            if not spot:
                return
            if e.char and e.char in "0123456789." and len(typed) < 5:
                typed.append(e.char)
            elif e.keysym == "BackSpace" and typed:
                typed.pop()
            elif e.keysym in ("Return", "KP_Enter"):
                try:
                    cm = float("".join(typed))
                except ValueError:
                    return
                say(on_record(*spot, cm) + ".   Click the next object")
                spot.clear()
                typed.clear()
                return
            ask()
        say("Click an object to read its distance")
        self.pic.bind("<Button-1>", click)
        self.root.bind("<Key>", key)
        self.go = False
        while not self.go:
            self._background(lambda: time.sleep(.05))
        self.pic.unbind("<Button-1>")
        self.root.unbind("<Key>")

    def close(self):
        self.root.destroy()

