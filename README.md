# ESP32 depth camera

This turns a cheap ESP32-CAM into a depth camera. It takes **one photo with one lens** and works out how far away things are, on the ESP32 itself. There is no second camera, laser or neural network.

It works by using a lens flaw called chromatic aberration: a lens focuses red, green and blue light at slightly different distances.

![A photo of a paper staircase is split into colors, matched to a distance, and turned into a depth map](docs/4_photo_to_map.png)

## How it works

### 1. Each color focuses at a different distance

A color photo is really three pictures: one red, one green and one blue. Which one is sharp depends on how far away the object is.

- **Close:** the blue picture is sharpest.
- **Middle:** the green picture is sharpest.
- **Far:** the red picture is sharpest.

![The red, green and blue pictures of an eye chart at 12, 20 and 50 cm. Blue is sharpest at 12 cm, green at 20 cm, red at 50 cm](docs/1_sharpest_color.png)

This drawing exaggerates the effect so it is easy to see.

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

## Test photos

These are some of the best results. Each pair is a photo and the depth map the ESP32 made from it. Red is near, blue is far, purple is 30 cm or more, and gray means it couldn't tell.

![Six test photos with their depth maps: a folded banknote, a tilted page, a candy pack, a folded cloth, a page seen edge-on and a crumpled wrapper](docs/5_test_photos.png)

The black and white photos are from the live map, which sends only the green picture to save time. The small cross is the spot being measured. The candy pack was mapped with an earlier version of the program. See [Limits](#limits) for what doesn't work well.

## Compared with other methods

These ways of getting depth from one photo all ran on the same ESP32, on the same photos:

- **Color blur:** this project.
- **Green only:** the same idea, but using the blur of just one color.
- **FastDepth:** a small neural network trained on photos of rooms.

![Depth maps from color blur, green only and FastDepth for eight test scenes](docs/6_comparison.png)

All the flat sheets were about 14.7 cm away, so a correct map is one even color. FastDepth has its own color scale because its answers were about ten times too large.

- **Printed room:** FastDepth saw the room in the picture, about 2.6 m deep. Color blur mostly saw a flat sheet about 14 cm away, and gave no answer on the plain walls.
- **Blurred print:** green only thought the soft print was closer than it was. Color blur wasn't fooled.
- **False color blur:** this sheet was printed to fool color blur, and it partly worked. It read 12.8 cm, and 37% of the sheet was more than 15% off.
- **Blank paper:** color blur gave no answer, which is the right response. The other two made up distances.

FastDepth is made for whole rooms, so these close-up tests don't suit it. In a real room it gave a believable result, while color blur couldn't measure most of the view.

## How well it works

| | Live map | Full-quality map |
|---|---|---|
| Time per map | about 2 s | about 5 s, plus taking the photo |
| Typical error, flat pages | 3.0% | 2.7% |
| Typical error, folded banknotes | 3.6% | 2.9% |
| Typical error, paper stairs | 2.0% | 1.7% |

These come from photos with known distances, about 8 to 30 cm away. Many of the same photos were used to tune the program, so expect somewhat larger errors on new scenes.

### Limits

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

## License and credit

© 2026 jackcappo. The code, pictures and text are under the [Creative Commons Attribution 4.0 license](LICENSE) (CC BY 4.0). You can use, change and share them, including commercially, **as long as you give credit**. If you share this project, or anything that includes or adapts it, include this line and say if you made changes:

> Based on [ESP32 depth camera](https://github.com/jackcappo/esp32-depth-camera) by jackcappo, licensed under [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/).
