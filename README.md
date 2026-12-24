# ESP32 depth camera

This turns a cheap ESP32-CAM into a depth camera. It takes **one photo with one lens** and works out how far away things are, on the ESP32 itself. There is no second camera, laser or neural network.

It works by using a lens flaw called chromatic aberration: a lens focuses red, green and blue light at slightly different distances.

![A photo of a paper staircase is split into colors, matched to a distance, and turned into a depth map](docs/4_photo_to_map.png)

## How it works

### 1. Each color focuses at a different distance

A color photo is really three pictures: one red, one green and one blue. Watch which one is sharp as the object moves.

![Animation: as an object moves away, the blue picture is sharp first, then green, then red](docs/moving_object.gif)

- **Close:** the blue picture is sharpest.
- **Middle:** the green picture is sharpest.
- **Far:** the red picture is sharpest.

![The red, green and blue pictures of an eye chart at 12, 20 and 50 cm. Blue is sharpest at 12 cm, green at 20 cm, red at 50 cm](docs/1_sharpest_color.png)

These drawings exaggerate the effect so it is easy to see.

### 2. What the real camera sees

The ESP32-CAM's standard lens has a much weaker effect. Up close, all three colors are blurry, and red is always the blurriest. So the program doesn't just look for the sharpest color. It compares **how blurry each color is**.

![Real photos of a printed page at 8, 20 and 40 cm, split into red, green and blue](docs/2_real_photos.png)

The blur numbers come from this camera's calibration.

### 3. Why it takes three colors

Something looks equally blurry when it's a bit too close or a bit too far, so one color leaves two possible distances. Only one distance fits all three.

![With green alone, 14 cm and 35 cm look the same. With all three colors only 14 cm fits](docs/3_why_three_colors.png)

### 4. Repeat across the photo

The ESP32 does this for 1,632 small overlapping squares, then joins them into smooth surfaces. Squares with nothing to measure stay gray.

**Try it yourself:** download [docs/interactive.html](docs/interactive.html), open it in a browser and drag the slider.

## How well it works

| | Live map | Full-quality map |
|---|---|---|
| Time per map | about 2 s | about 5 s, plus taking the photo |
| Typical error, flat pages | 3.0% | 2.7% |
| Typical error, folded banknotes | 3.6% | 2.9% |
| Typical error, paper stairs | 2.0% | 1.7% |

These come from photos with known distances, about 8 to 30 cm away. Many of the same photos were used to tune the program, so expect somewhat larger errors on new scenes.

**Limits**

- It needs visible detail. Blank walls, plain surfaces and glare can't be measured.
- With the standard lens it can't tell distances apart beyond about 30 cm.
- The camera and the scene should hold still.
- Small wrong patches can appear beside shadows and at edges.

## Run it

You need an AI-Thinker ESP32-CAM with an OV2640 camera and 4 MB of PSRAM, a USB base or serial adapter, Python, and [PlatformIO](https://platformio.org/).

Load the program onto the board. This replaces what's on it.

```
cd firmware
python -m platformio run -t upload
```

Then start the viewer:

```
cd viewer
pip install -r requirements.txt
python live_map.py
```

- `live_map.py` shows a live depth map. Click to read a distance.
- `depth_map.py` makes one full-quality map each time you press Space.

If the board isn't found, add its port, for example `--port COM7`. The board does the depth calculation; the PC only shows the result.

### Your camera will need its own calibration

`firmware/lib/depth/depth_tables.h` describes the lens of the camera this was built with. Even cameras of the same model focus a little differently, so distances from another board may be off. The calibration tools aren't included here.

## Files

- `firmware/src/main.cpp`: takes raw photos and answers commands over USB. All commands are listed at the top.
- `firmware/lib/depth/`: the depth calculation, in plain C.
- `viewer/`: the PC programs that show the map.
- `docs/`: the pictures and the interactive page.
