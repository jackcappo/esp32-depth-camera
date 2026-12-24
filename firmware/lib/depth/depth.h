// Distance of every patch from one photo, by the difference in blur between red, green and blue.
// The light version of the Python program (light_depth.py and surfaces.py), in plain C with 32-bit floats.
#pragma once
#include <stddef.h>
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

#define DEPTH_ROWS 34
#define DEPTH_COLS 48
#define DEPTH_PATCHES (DEPTH_ROWS * DEPTH_COLS)      // patch (r, c) is centred on photo pixel (24 + 16 r, 24 + 16 c)
#define DEPTH_UNIT 24990                             // photo brightness 1.0

// Fills in (R, G, B) of pixels x0, x0 + step ... below x1 of photo row y (0..575); rgb is where pixel 0 would go.
// Rows are asked for more than once.
typedef void (*depth_rows)(void *from, int y, int x0, int x1, int step, int16_t *rgb);

typedef struct {
  float cm[DEPTH_PATCHES];          // smoothed distance from the camera face
  uint8_t valid[DEPTH_PATCHES];     // 1 where there was enough detail
  float single[DEPTH_PATCHES];      // 1/m from the lens, before smoothing
  float sd[DEPTH_PATCHES];
  uint8_t ok[DEPTH_PATCHES];        // 1 where the patch itself could be measured
  float stripes[3];
  size_t memory;                    // most working memory in use at once, bytes
  uint32_t ms[3];                   // time for: reading blocks, matching, smoothing (if depth_clock is set)
} depth_result;

extern uint32_t (*depth_clock)(void);                // milliseconds
// Optional second processor: start(job, arg) runs job(arg) on it, wait() returns once it is done (or if none runs)
extern void (*depth_start)(void (*job)(void *), void *arg);
extern void (*depth_wait)(void);

extern void (*depth_photo_done)(void);               // optional: depth_look calls it once it no longer needs the photo
extern int depth_green_only;                         // 1: use only how blurred green is, for comparison. Much more easily fooled
extern void *depth_quick;                            // optional: DEPTH_QUICK bytes of the processor's own memory
#define DEPTH_QUICK (2 * 6 * 32 * 32 * 4)

// apart: 1 if red still lies a quarter pixel up and left of green, and blue as far down and right (raw rows).
// mem: working memory, about 1.2 MB. mean: average R, G, B of the photo. Returns 0, or -1 if mem is too small.
int depth_run(depth_rows rows, void *from, int apart, const float mean[3], int rounds, void *mem, size_t size, depth_result *out);

// One answer for one area of the photo: the surface in its middle, taken as flat. Far quicker than the whole map.
typedef struct {
  int32_t found;                    // 1: usable. 0: too little detail. 2: beyond the last distance that can be told
  float cm, plus_minus;             // straight ahead from the camera face to the surface at the middle of the area; true value
                                    // within plus_minus 9 times out of 10
  float tilt_x, tilt_y;             // degrees; positive: the surface comes nearer to the right / downwards
  float share;                      // part of the area that belongs to this surface
  int32_t area[4];                  // patches used: first row, first column, rows, columns
  float stripes[3];
  uint32_t ms[3];                   // time for: reading blocks, matching, fitting
} depth_reading;

// Shortcuts for depth_look, added together:
#define DEPTH_HALF 1         // half of the blocks and patches, in a chessboard pattern: twice as fast, hardly less accurate
#define DEPTH_SAME_LAMPS 2   // take the lamp stripes from out->stripes, from an earlier photo in the same light
#define DEPTH_MAP 4          // also fill in cm and valid of the area, lightly smoothed

// area as in depth_reading, cut off at the borders. single, sd and ok of its patches are left in `out`
int depth_look(depth_rows rows, void *from, int apart, const float mean[3], const int32_t area[4], int how, void *mem, size_t size,
               depth_result *out, depth_reading *answer);

// Photo rows straight from a raw 1600 x 1152 frame of an OV2640, one byte per pixel (BGBG / GRGR).
void depth_raw_rows(void *raw_frame, int y, int x0, int x1, int step, int16_t *rgb);
void depth_raw_mean(const uint8_t *raw_frame, float mean[3]);

#ifdef __cplusplus
}
#endif
