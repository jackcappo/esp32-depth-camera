#pragma GCC optimize("O3")            // the ESP32 is otherwise built for small size
#include "depth.h"
#include <math.h>
#include <string.h>
// On the ESP32 code and tables are read from slow flash through a small cache; the busiest go in the chip's own memory
#ifdef ESP_PLATFORM
#define DEPTH_NEAR __attribute__((section(".dram1.depth")))
#define DEPTH_HOT __attribute__((section(".iram1.depth"), noinline))
#else
#define DEPTH_NEAR
#define DEPTH_HOT
#endif
#include "depth_tables.h"

#define N DEPTH_PATCHES
#define LOCAL 48                    // pixels averaged to even out light and colour
#define EVEN_ROWS (BLOCK + HOP)     // one strip of blocks in use, the next being filled
#define EVERY 4                     // the evening-out factor changes slowly: worked out every 4 pixels
#define FOURS (IMG_W / EVERY)
#define LONG 31                     // rows averaged to separate lamp stripes from the scene
#define LOG_ROWS (LOCAL + 1)        // kept for that: from 24 rows behind to 23 ahead
#define THIN 4                      // lamp stripes are seen just as well on every 4th column
#define LOG_UNIT 5000.f
#define NUMBERS (RINGS * 6)
#define EVEN_UNIT 4000              // evened-out photo is stored as whole numbers of 1/4000; its average is 1
#define BLOCKS_Y (ROWS + 1)
#define BLOCKS_X (COLS + 1)
#define FOCAL 751.f                 // pixels, as in calibrate_lens.py
typedef char sizes_agree[(ROWS == DEPTH_ROWS && COLS == DEPTH_COLS) ? 1 : -1];

uint32_t (*depth_clock)(void) = 0;
void (*depth_start)(void (*job)(void *), void *arg) = 0;
void (*depth_wait)(void) = 0;
static void start(void (*job)(void *), void *arg) { if (depth_start) depth_start(job, arg); else job(arg); }
static void wait(void) { if (depth_wait) depth_wait(); }
static void both(void (*job)(void *), void *one, void *two) { start(job, one); job(two); wait(); }
void (*depth_photo_done)(void) = 0;
int depth_green_only = 0;
void *depth_quick = 0;
static uint32_t now(void) { return depth_clock ? depth_clock() : 0; }

// ---- small helpers ----

typedef struct { uint8_t *p; size_t used, size, most; int full; } arena;

static void *take(arena *a, size_t n) {
  n = (n + 15) & ~(size_t)15;
  if (a->used + n > a->size) { a->full = 1; return 0; }
  void *q = a->p + a->used;
  a->used += n;
  if (a->used > a->most) a->most = a->used;
  return q;
}

static int mirror(int y, int n) { return y < 0 ? -1 - y : y >= n ? 2 * n - 1 - y : y; }

// k-th smallest (from 0); reorders a
static float kth(float *a, int n, int k) {
  int lo = 0, hi = n - 1;
  while (lo < hi) {
    float p = a[(lo + hi) / 2];
    int i = lo, j = hi;
    while (i <= j) {
      while (a[i] < p) i++;
      while (a[j] > p) j--;
      if (i <= j) { float t = a[i]; a[i++] = a[j]; a[j--] = t; }
    }
    if (k <= j) hi = j; else if (k >= i) lo = i; else break;
  }
  return a[k];
}

static float median(float *a, int n) {
  float m = kth(a, n, n / 2);
  return n & 1 ? m : (m + kth(a, n, n / 2 - 1)) / 2;
}

// Natural logarithm, about 1e-6 accurate, several times faster than logf on the ESP32
static inline float fast_log(float x) {
  union { float f; uint32_t i; } u = {x};
  int e = (int)(u.i >> 23) - 127;
  u.i = (u.i & 0x7fffff) | 0x3f800000;
  if (u.f > 1.41421356f) { u.f *= .5f; e++; }
  float t = (u.f - 1) / (u.f + 1), s = t * t;
  return 2 * t * (1 + s * (1 / 3.f + s * (1 / 5.f + s * (1 / 7.f)))) + e * .69314718f;
}

static float from_half(uint16_t h) {
  union { uint32_t i; float f; } u;
  int e = (h >> 10) & 31;
  if (!e) { float f = (h & 1023) * 5.9604645e-8f; return h & 0x8000 ? -f : f; }
  u.i = (uint32_t)(h & 0x8000) << 16 | (uint32_t)(e + 112) << 23 | (uint32_t)(h & 1023) << 13;
  return u.f;
}

// ---- photo rows from a raw frame ----

// Red and blue lie a quarter pixel off green here; two_blocks() makes up for that.
DEPTH_HOT void depth_raw_rows(void *raw_frame, int y, int x0, int x1, int step, int16_t *rgb) {
  const uint8_t *p = (const uint8_t *)raw_frame + 2 * y * 2 * IMG_W + 2 * x0, *q = p + 2 * IMG_W;
  rgb += 3 * x0;
  for (int x = x0; x < x1; x += step, p += 2 * step, q += 2 * step, rgb += 3 * step) {
    rgb[0] = (int16_t)(q[1] * (DEPTH_UNIT / 255));
    rgb[1] = (int16_t)((p[1] + q[0]) * (DEPTH_UNIT / 510));
    rgb[2] = (int16_t)(p[0] * (DEPTH_UNIT / 255));
  }
}

void depth_raw_mean(const uint8_t *f, float mean[3]) {
  uint32_t r = 0, g = 0, b = 0;                // at most 255 x 921600, fits
  for (int y = 0; y < 2 * IMG_H; y += 2) {
    const uint8_t *p = f + y * 2 * IMG_W, *q = p + 2 * IMG_W;
    for (int x = 0; x < 2 * IMG_W; x += 2) { b += p[x]; g += p[x + 1] + q[x]; r += q[x + 1]; }
  }
  const float n = 255.f * IMG_H * IMG_W;
  mean[0] = r / n; mean[1] = g / (2 * n); mean[2] = b / n;
}

// ---- step 1: how much detail of each size every block has, in each colour ----

static float turns[8 * 6], window[BLOCK], window_low[3];      // window_low: its only three bins
static uint8_t flipped[BLOCK];

// One bin of a transformed block that counts. Moving red by a quarter pixel along both axes multiplies its
// spectrum by H, blue's by the opposite turn; here is what that does to powers and colour matches.
typedef struct { int16_t at, opposite; uint8_t ring; float weight, power, re, im, re2, im2; } bin;
static bin BINS[BINS_USED];
static int bins;
static float halves[RINGS];

static void prepare(int apart) {
  for (int k = 0; k < 8; k++)
    for (int j = 1; j <= 3; j++) {
      turns[k * 6 + 2 * j - 2] = cosf(6.2831853f * k * j / BLOCK);
      turns[k * 6 + 2 * j - 1] = -sinf(6.2831853f * k * j / BLOCK);
    }
  float s = 0;
  for (int k = 0; k < BLOCK; k++) {
    window[k] = .5f - .5f * cosf(6.2831853f * k / BLOCK);
    s += window[k] * window[k];
    int r = 0;
    for (int b = 1, j = k; b < BLOCK; b <<= 1, j >>= 1) r = r << 1 | (j & 1);
    flipped[k] = (uint8_t)r;
  }
  for (int k = 0; k < BLOCK; k++) window[k] /= sqrtf(s);
  for (int k = 0; k < 3; k++) {
    window_low[k] = 0;
    for (int x = 0; x < BLOCK; x++) window_low[k] += window[x] * cosf(6.2831853f * x * k / BLOCK);
  }
  window_low[2] = window_low[1];                     // bin -1 mirrors bin 1; a Hann window has no imaginary part
  float turn[BLOCK][2];                              // the quarter-pixel move along one axis
  for (int f = 0; f < BLOCK; f++) {
    turn[f][0] = turn[f][1] = 0;
    for (int k = 0; k < TAPS; k++) {
      float t = 6.2831853f * (f < BLOCK / 2 ? f : f - BLOCK) * (k - TAPS / 2) / BLOCK;
      turn[f][0] += SHIFT[k] * cosf(t);
      turn[f][1] -= SHIFT[k] * sinf(t);
    }
  }
  bins = 0;
  memset(halves, 0, sizeof halves);
  for (int v = 0; v < BLOCK; v++)
    for (int u = 0; u <= BLOCK / 2; u++) {
      int k = v * (BLOCK / 2 + 1) + u;
      if (RING_OF[k] == 255) continue;
      halves[RING_OF[k]] += RING_HALVES[k];
    }
  for (int v = 0; v < BLOCK; v++)
    for (int u = 0; u <= BLOCK / 2; u++) {
      int k = v * (BLOCK / 2 + 1) + u, g = RING_OF[k];
      if (g == 255) continue;
      const float *a = turn[u], *b = turn[v];
      float re = apart ? a[0] * b[0] - a[1] * b[1] : 1, im = apart ? a[0] * b[1] + a[1] * b[0] : 0;
      float w = RING_HALVES[k] / (4 * halves[g]);
      BINS[bins++] = (bin){(int16_t)(v * BLOCK + u), (int16_t)((BLOCK - v) % BLOCK * BLOCK + (BLOCK - u) % BLOCK), (uint8_t)g, w,
                           w * (re * re + im * im), w * re, w * im, w * (re * re - im * im), w * 2 * re * im};
    }
}

// In-place complex FFT of 32 points, already in flipped order: four transforms of 8, then eight of 4
typedef char fft_is_made_for_32[BLOCK == 32 ? 1 : -1];
static DEPTH_HOT void fft(float *re, float *im) {
  const float h = .70710678f;
  for (int n = 0; n < 32; n += 8) {
    float *r = re + n, *m = im + n;
    float a = r[0] + r[1], b = r[0] - r[1], c = r[2] + r[3], d = r[2] - r[3];
    float e = m[0] + m[1], f = m[0] - m[1], g = m[2] + m[3], k = m[2] - m[3];
    float r0 = a + c, m0 = e + g, r2 = a - c, m2 = e - g, r1 = b + k, m1 = f - d, r3 = b - k, m3 = f + d;
    a = r[4] + r[5]; b = r[4] - r[5]; c = r[6] + r[7]; d = r[6] - r[7];
    e = m[4] + m[5]; f = m[4] - m[5]; g = m[6] + m[7]; k = m[6] - m[7];
    float r4 = a + c, m4 = e + g, r6 = e - g, m6 = c - a, x = b + k, y = f - d, z = b - k, w = f + d;
    float r5 = (x + y) * h, m5 = (y - x) * h, r7 = (w - z) * h, m7 = -(z + w) * h;
    r[0] = r0 + r4; m[0] = m0 + m4; r[4] = r0 - r4; m[4] = m0 - m4;
    r[1] = r1 + r5; m[1] = m1 + m5; r[5] = r1 - r5; m[5] = m1 - m5;
    r[2] = r2 + r6; m[2] = m2 + m6; r[6] = r2 - r6; m[6] = m2 - m6;
    r[3] = r3 + r7; m[3] = m3 + m7; r[7] = r3 - r7; m[7] = m3 - m7;
  }
  const float *t = turns;
  for (int k = 0; k < 8; k++, t += 6) {
    float *r = re + k, *m = im + k;
    float r1 = r[8] * t[2] - m[8] * t[3], m1 = r[8] * t[3] + m[8] * t[2];
    float r2 = r[16] * t[0] - m[16] * t[1], m2 = r[16] * t[1] + m[16] * t[0];
    float r3 = r[24] * t[4] - m[24] * t[5], m3 = r[24] * t[5] + m[24] * t[4];
    float a = r[0] + r1, b = r[0] - r1, c = r2 + r3, d = r2 - r3;
    float e = m[0] + m1, f = m[0] - m1, g = m2 + m3, h2 = m2 - m3;
    r[0] = a + c; m[0] = e + g; r[16] = a - c; m[16] = e - g;
    r[8] = b + h2; m[8] = f - d; r[24] = b - h2; m[24] = f + d;
  }
}

// Two real blocks at once, as the real and imaginary part. row: evened-out photo rows; at, at2: first number in each.
static DEPTH_HOT void spectrum(const int16_t *const *row, int at, int at2, float *re, float *im) {
  int32_t t1 = 0, t2 = 0;
  for (int y = 0; y < BLOCK; y++) {
    const int16_t *p = row[y] + at, *q = row[y] + at2;
    float *pr = re + flipped[y] * BLOCK, *pi = im + flipped[y] * BLOCK;
    const float wy = window[y] * (1.f / EVEN_UNIT);
    int32_t s1 = 0, s2 = 0;
    for (int x = 0; x < BLOCK; x++, p += 3, q += 3) {
      const int k = flipped[x];
      const float w = wy * window[x];
      s1 += *p; s2 += *q;
      pr[k] = *p * w;
      pi[k] = *q * w;
    }
    t1 += s1; t2 += s2;
    fft(pr, pi);
  }
  // taking the average off beforehand only changes the lowest bins, so do it here
  const float m1 = t1 * (1.f / ((float)EVEN_UNIT * BLOCK * BLOCK)), m2 = t2 * (1.f / ((float)EVEN_UNIT * BLOCK * BLOCK));
  static const int low[3] = {0, 1, BLOCK - 1};
  for (int y = 0; y < BLOCK; y++)
    for (int k = 0; k < 3; k++) {
      float w = window[y] * window_low[k];
      re[flipped[y] * BLOCK + low[k]] -= m1 * w;
      im[flipped[y] * BLOCK + low[k]] -= m2 * w;
    }
  float r[4][BLOCK], i[4][BLOCK];
  static const uint8_t first[8] = {0, 4, 8, 12, 18, 21, 25, 29}, wide[8] = {4, 4, 4, 3, 3, 4, 4, 3};
  for (int n = 0; n < 8; n++) {                      // a few columns at a time; 15 to 17 are too fine to be used
    const int x = first[n], w = wide[n];
    for (int y = 0; y < BLOCK; y++) {
      const float *a = re + y * BLOCK + x, *b = im + y * BLOCK + x;
      for (int k = 0; k < w; k++) { r[k][y] = a[k]; i[k][y] = b[k]; }
    }
    for (int k = 0; k < w; k++) fft(r[k], i[k]);
    for (int y = 0; y < BLOCK; y++) {
      float *a = re + y * BLOCK + x, *b = im + y * BLOCK + x;
      for (int k = 0; k < w; k++) { a[k] = r[k][y]; b[k] = i[k][y]; }
    }
  }
}

typedef struct { float re[3][BLOCK * BLOCK], im[3][BLOCK * BLOCK]; } spectra;

// The 60 numbers of the blocks at column j and j2 (powers and colour matches in each ring)
static DEPTH_HOT void two_blocks(const int16_t *const *row, int j, int j2, float *out1, float *out2, spectra *f) {
  // six real signals: colours of the first and second block
  const int p = j * HOP * 3, q = j2 * HOP * 3;
  float o1[NUMBERS] = {0}, o2[NUMBERS] = {0};
  spectrum(row, p, p + 1, f->re[0], f->im[0]);
  spectrum(row, p + 2, q, f->re[1], f->im[1]);
  spectrum(row, q + 1, q + 2, f->re[2], f->im[2]);
  for (const bin *b = BINS; b < BINS + bins; b++) {
    const int a = b->at, c = b->opposite;
    float R[6], I[6];
    for (int s = 0; s < 3; s++) {                    // pull the two real signals apart again
      float ra = f->re[s][a], rc = f->re[s][c], ia = f->im[s][a], ic = f->im[s][c];
      R[2 * s] = ra + rc; I[2 * s] = ia - ic;
      R[2 * s + 1] = ia + ic; I[2 * s + 1] = rc - ra;
    }
    for (int s = 0; s < 2; s++) {
      float *o = (s ? o2 : o1) + b->ring * 6, *r = R + 3 * s, *i = I + 3 * s;
      o[0] += b->power * (r[0] * r[0] + i[0] * i[0]);
      o[1] += b->weight * (r[1] * r[1] + i[1] * i[1]);
      o[2] += b->power * (r[2] * r[2] + i[2] * i[2]);
      o[3] += b->re * (r[0] * r[1] + i[0] * i[1]) - b->im * (i[0] * r[1] - r[0] * i[1]);
      o[4] += b->re2 * (r[0] * r[2] + i[0] * i[2]) - b->im2 * (i[0] * r[2] - r[0] * i[2]);
      o[5] += b->re * (r[1] * r[2] + i[1] * i[2]) - b->im * (i[1] * r[2] - r[1] * i[2]);
    }
  }
  memcpy(out1, o1, sizeof o1);
  memcpy(out2, o2, sizeof o2);
}

static void log_row(const int16_t *rgb, int16_t *o) {
  for (int x = 0; x < IMG_W / THIN; x++) {
    int g = rgb[3 * THIN * x + 1];
    o[x] = (int16_t)lrintf(LOG_UNIT * fast_log((g < DEPTH_UNIT / 200 ? DEPTH_UNIT / 200 : g) * (1.f / DEPTH_UNIT)));
  }
}

// Strength of horizontal stripes from mains-powered lamps, gathered row by row. `logs` must hold rows y - 16 to y + 15.
static void lamp_stripes(int y, int16_t *logs, int32_t *lsum, float wave[3][4][2], float *total) {
  enum { THIN_W = IMG_W / THIN };
#define LOGS(y) (logs + ((y) % LOG_ROWS) * THIN_W)
  const int half = LONG / 2;
  if (y) {
    const int16_t *old = LOGS(mirror(y - half - 1, IMG_H));
    for (int x = 0; x < THIN_W; x++) lsum[x] -= old[x];
  }
  for (int k = y ? half : -half; k <= half; k++) {
    const int16_t *add = LOGS(mirror(y + k, IMG_H));
    for (int x = 0; x < THIN_W; x++) lsum[x] += add[x];
  }
  const int16_t *l = LOGS(y);
  float win = .5f - .5f * cosf(6.2831853f * y / (IMG_H - 1)), g[THIN_W / 4];
  *total += win;
  for (int i = 0; i < 4; i++) {
    for (int x = 0; x < THIN_W / 4; x++) g[x] = l[i * THIN_W / 4 + x] - lsum[i * THIN_W / 4 + x] * (1.f / LONG);
    float m = median(g, THIN_W / 4) / LOG_UNIT * win;
    for (int k = 0; k < 3; k++) {
      float t = FLICKER * (k + 1) * y;
      t = 6.2831853f * (t - (int)t);
      wave[k][i][0] += m * cosf(t);
      wave[k][i][1] += m * sinf(t);
    }
  }
}

typedef struct { int r0, c0, r1, c1, half; } part;    // patches worked on: first row and column, the ones after the last; every other one
typedef struct { const int16_t *row[BLOCK]; float *numbers; spectra *work; int next, end, step; } strip;

// Works through one strip of blocks, two at a time; the second processor may take part
static void strip_part(strip *t, spectra *work) {
  float spare[NUMBERS];
  for (int j, k; (j = __atomic_fetch_add(&t->next, 2 * t->step, __ATOMIC_RELAXED)) < t->end;) {
    k = j + t->step;
    two_blocks(t->row, j, k < t->end ? k : j, t->numbers + j * NUMBERS, k < t->end ? t->numbers + k * NUMBERS : spare, work);
  }
}
static void strip_job(void *arg) { strip *t = (strip *)arg; strip_part(t, t->work); }

#define BURNT(p) ((p)[0] > 24240 || (p)[1] > 24240 || (p)[2] > 24240)
static int32_t column[FOURS * 3];                    // sums over 4 columns and the 48 rows around the current one
static int32_t clipped[FOURS];                       // burnt-out pixels among them

static DEPTH_HOT void add_row(const int16_t *p, int sign, int from, int to) {
  p += 12 * from;
  for (int x = from; x < to; x++, p += 12) {
    int32_t *c = column + 3 * x;
    c[0] += sign * (p[0] + p[3] + p[6] + p[9]);
    c[1] += sign * (p[1] + p[4] + p[7] + p[10]);
    c[2] += sign * (p[2] + p[5] + p[8] + p[11]);
    clipped[x] += sign * (BURNT(p) + BURNT(p + 3) + BURNT(p + 6) + BURNT(p + 9));
  }
}

// The evening-out factor of each colour at every 4th column, from the sums in `column`: how bright it is around there
static DEPTH_HOT void factors(part on, int y, const float mean[3], float *local, uint8_t *burnt, float out[FOURS + 1][3]) {
  const float scale = 1.f / ((float)DEPTH_UNIT * LOCAL * LOCAL);
  const float tone[3] = {1 / (3 * mean[0]), 1 / (3 * mean[1]), 1 / (3 * mean[2])};
  const int f0 = on.c0 * HOP / EVERY, f1 = ((on.c1 - 1) * HOP + 48) / EVERY;
  int32_t box[3] = {0, 0, 0};                        // at most 25000 x 48 x 48, fits
  int burning = 0, r = (y - 24) / HOP, centre = y >= 24 && (y - 24) % HOP == 0 && r < on.r1;
  for (int x = f0; x <= f1; x++) {                   // the 48 columns around column 4 x
    for (int k = x > f0 ? LOCAL / 8 - 1 : -LOCAL / 8; k < LOCAL / 8; k++) {
      int i = mirror(x + k, FOURS);
      for (int s = 0; s < 3; s++) box[s] += column[3 * i + s];
      burning += clipped[i];
    }
    if (x > f0) {
      int i = mirror(x - LOCAL / 8 - 1, FOURS);
      for (int s = 0; s < 3; s++) box[s] -= column[3 * i + s];
      burning -= clipped[i];
    }
    const int at = 4 * x - 24;
    const float l[3] = {box[0] * scale, box[1] * scale, box[2] * scale};
    if (centre && at >= 0 && at % HOP == 0 && at / HOP < COLS) {
      int k = r * COLS + at / HOP;
      memcpy(local + 3 * k, l, sizeof l);
      burnt[k] = burning * 4 > LOCAL * LOCAL;
    }
    float light = sqrtf(l[0] * tone[0] + l[1] * tone[1] + l[2] * tone[2]) * (EVEN_UNIT / (float)DEPTH_UNIT);
    for (int s = 0; s < 3; s++) out[x][s] = light / (l[s] > .01f ? l[s] : .01f);
  }
}

// Quick version: sums of 4 x 4 pixels, from every other row, kept for as long as they are needed
#define KEPT 16
typedef struct { int32_t sum[KEPT][FOURS][3]; uint8_t clipped[KEPT][FOURS]; int have; } cells;

// How uneven the green in every 16 x 16 pixels is, as a share of its brightness: the middle of patch (r, c) is at
// (r + 1, c + 1). Below what noise can do it counts as nothing.
static float rough[ROWS + 2][COLS + 2];

static DEPTH_HOT void roughness(const cells *c, int row, int from, int to) {
  const float unit = 1.f / (16 * DEPTH_UNIT);
  for (int i = from; i < to && i < COLS + 2; i++) {
    float mean = 0, dy = 0, dx = 0, all = 0;
    for (int y = 0; y < 4; y++) {
      const int32_t (*s)[3] = &c->sum[(4 * row + y) % KEPT][4 * i];
      for (int x = 0; x < 4; x++) {
        const float g = s[x][1] * unit;
        mean += g; all += g * g; dy += g * (y - 1.5f); dx += g * (x - 1.5f);
      }
    }
    const float left = all - mean * mean / 16 - (dy * dy + dx * dx) / 20;      // without an even slope of the light
    mean = mean / 16 > .02f ? mean / 16 : .02f;
    const float share = left / (13 * mean * mean), noise = 4 * 1.56e-4f / 16 / mean;
    rough[row][i] = share > noise && share > .006f * .006f ? share : 0;
  }
}

// Moves `column` from the 12 rows of cells around row 4 (g - 1) to those around row 4 g; first: starts there
static DEPTH_HOT void next_cells(cells *c, depth_rows rows, void *from, int g, int first, int s0, int s1, int16_t *p) {
  static int started;                                // first row of cells that was made
  if (first) { started = IMG_H; memset(rough, 0, sizeof rough); }
  for (int k = first ? g - LOCAL / 8 : g + LOCAL / 8 - 1; k < g + LOCAL / 8; k++) {
    const int m = mirror(k, IMG_H / EVERY);
    for (; c->have < m; ) {
      const int n = ++c->have, slot = n % KEPT;
      if (n < m - KEPT / 2) continue;                // above the area: never needed
      if (n < started) started = n;
      memset(c->sum[slot], 0, sizeof c->sum[slot]);
      memset(c->clipped[slot], 0, sizeof c->clipped[slot]);
      for (int y = 1; y < 4; y += 2) {
        rows(from, 4 * n + y - (y > 1), s0 * EVERY, s1 * EVERY, 1, p);
        const int16_t *q = p + 12 * s0;
        for (int x = s0; x < s1; x++, q += 12) {
          int32_t *o = c->sum[slot][x];
          o[0] += 2 * (q[0] + q[3] + q[6] + q[9]);
          o[1] += 2 * (q[1] + q[4] + q[7] + q[10]);
          o[2] += 2 * (q[2] + q[5] + q[8] + q[11]);
          c->clipped[slot][x] += 2 * (BURNT(q) + BURNT(q + 3) + BURNT(q + 6) + BURNT(q + 9));
        }
      }
      if (n % 4 == 3 && n / 4 < ROWS + 2 && n - 3 >= started) roughness(c, n / 4, (s0 + 3) / 4, s1 / 4);
    }
    for (int x = s0; x < s1; x++) {
      for (int s = 0; s < 3; s++) column[3 * x + s] += c->sum[m % KEPT][x][s];
      clipped[x] += c->clipped[m % KEPT][x];
    }
  }
  if (first) return;
  const int m = mirror(g - LOCAL / 8 - 1, IMG_H / EVERY) % KEPT;
  for (int x = s0; x < s1; x++) {
    for (int s = 0; s < 3; s++) column[3 * x + s] -= c->sum[m][x][s];
    clipped[x] -= c->clipped[m][x];
  }
}

// Fills numbers (BLOCKS_Y x BLOCKS_X x 60), local colour of each patch, burnt-out patches, and lamp stripes
static int read_photo(depth_rows rows, void *from, part on, int lamps, const float mean[3], arena *a, float *numbers, float *local,
                      uint8_t *burnt, float stripes[3]) {
  int16_t *even = take(a, EVEN_ROWS * IMG_W * 3 * sizeof *even);
  int32_t *lsum = take(a, IMG_W / THIN * sizeof *lsum);
  int16_t *logs = take(a, LOG_ROWS * IMG_W / THIN * sizeof *logs);
  spectra *work = depth_quick ? depth_quick : take(a, 2 * sizeof *work);
  cells *coarse = on.half ? take(a, sizeof *coarse) : 0;
  int logged = 0;
  if (a->full) return -1;
  static float wave[3][4][2], factor[FOURS + 1][3], leaving[FOURS + 1][3], coming[FOURS + 1][3];
  static int16_t p[IMG_W * 3];                       // photo rows are made when needed: cheaper than keeping them
  float total = 0;
  memset(wave, 0, sizeof wave);
  memset(lsum, 0, IMG_W / THIN * sizeof *lsum);
  memset(column, 0, sizeof column);
  memset(clipped, 0, sizeof clipped);
  static strip job;
  const int whole = !on.r0 && !on.c0 && on.r1 == ROWS && on.c1 == COLS;
  const int y0 = on.r0 * HOP, y1 = (on.r1 - 1) * HOP + 48, f0 = on.c0 * HOP / EVERY, f1 = ((on.c1 - 1) * HOP + 48) / EVERY;
  const int s0 = f0 > LOCAL / 8 ? f0 - LOCAL / 8 : 0, s1 = f1 + LOCAL / 8 < FOURS ? f1 + LOCAL / 8 : FOURS;   // and around it
  const int x0 = s0 * EVERY, x1 = s1 * EVERY;
  for (int y = 0, k = 0; lamps && !whole && y < IMG_H; y++) { // lamp stripes take the full height, whatever the area
    for (; k <= y + LONG / 2 && k < IMG_H; k++) {
      rows(from, k, 0, IMG_W, THIN, p);
      log_row(p, logs + k % LOG_ROWS * (IMG_W / THIN));
    }
    lamp_stripes(y, logs, lsum, wave, &total);
  }
  for (int y = y0; y < y1; y++) {
    if (on.half) {                                   // worked out every 4 rows, in between on straight lines
      const int g = y / EVERY;
      if (y == y0) {
        coarse->have = -1;
        next_cells(coarse, rows, from, g, 1, s0, s1, p);
        factors(on, y, mean, local, burnt, coming);
      }
      if (y % EVERY == 0) {
        memcpy(leaving, coming, sizeof leaving);
        next_cells(coarse, rows, from, g + 1, 0, s0, s1, p);
        factors(on, y + EVERY, mean, local, burnt, coming);
      }
      const float t = (y % EVERY) * (1.f / EVERY);
      for (int x = f0; x <= f1; x++) for (int s = 0; s < 3; s++) factor[x][s] = leaving[x][s] + t * (coming[x][s] - leaving[x][s]);
      if (whole && lamps) {
        for (; logged <= y + LONG / 2 && logged < IMG_H; logged++) {
          rows(from, logged, 0, IMG_W, THIN, p);
          log_row(p, logs + logged % LOG_ROWS * (IMG_W / THIN));
        }
        lamp_stripes(y, logs, lsum, wave, &total);
      }
      rows(from, y, f0 * EVERY, f1 * EVERY, 1, p);
    } else {
      // average over rows y-24 .. y+23, mirrored at the borders; exact because the sums are whole numbers
      for (int k = y > y0 ? LOCAL / 2 - 1 : -LOCAL / 2; k < LOCAL / 2; k++) {
        rows(from, mirror(y + k, IMG_H), x0, x1, 1, p);
        add_row(p, 1, s0, s1);
        if (whole && lamps && y + k >= 0 && y + k < IMG_H) log_row(p, logs + (y + k) % LOG_ROWS * (IMG_W / THIN));
      }
      if (y > y0) { rows(from, mirror(y - LOCAL / 2 - 1, IMG_H), x0, x1, 1, p); add_row(p, -1, s0, s1); }
      if (whole && lamps) lamp_stripes(y, logs, lsum, wave, &total);
      rows(from, y, x0, x1, 1, p);
      factors(on, y, mean, local, burnt, factor);
    }
    int16_t *o = even + (y % EVEN_ROWS) * IMG_W * 3;
    for (int i = f0; i < f1; i++) {
      for (int s = 0; s < 3; s++) {
        const float g = factor[i][s] * (1 << 26);                       // whole numbers from here: the factor stays below 16
        int32_t now = (int32_t)g, change = (int32_t)((factor[i + 1][s] * (1 << 26) - g) * (1.f / EVERY));
        const int16_t *q = p + 3 * EVERY * i + s;
        int16_t *out = o + 3 * EVERY * i + s;
        for (int x = 0; x < EVERY; x++, now += change) {
          int32_t e = (int32_t)(((int64_t)(q[3 * x] * 64) * now) >> 32);
          out[3 * x] = (int16_t)(e > 32000 ? 32000 : e);
        }
      }
    }
    if (y >= y0 + BLOCK - 1 && (y - BLOCK + 1) % HOP == 0) {
      if (y >= y0 + BLOCK) strip_part(&job, work + 1);    // help finish the previous strip; its rows are about to be overwritten
      wait();
      for (int k = 0; k < BLOCK; k++) job.row[k] = even + ((y - BLOCK + 1 + k) % EVEN_ROWS) * IMG_W * 3;
      job.numbers = numbers + (size_t)(y - BLOCK + 1) / HOP * BLOCKS_X * NUMBERS;
      job.work = work;
      job.step = on.half ? 2 : 1;
      job.next = on.c0 + (on.half && (((y - BLOCK + 1) / HOP + on.c0) & 1));
      job.end = on.c1 + 1;
      start(strip_job, &job);
    }
  }
  strip_part(&job, work + 1);
  wait();
  for (int k = 0; lamps && k < 3; k++) {
    float e = 0;
    for (int i = 0; i < 4; i++) e += wave[k][i][0] * wave[k][i][0] + wave[k][i][1] * wave[k][i][1];
    stripes[k] = 2 / total * sqrtf(e / 4);
  }
  return 0;
}

// ---- step 2: which distance fits those numbers best ----

#define COARSE 5
#define LOOSE .4f
#define STRAY .8f                                    // how far single rings may lie off a smooth texture, as logarithm
#define STEEP 1.2f
enum { GREEN, RED_TINT, BLUE_TINT, RATIOS, COLUMNS = 8 };   // see make_tables.py
static float T[SCORED][2][RINGS][COLUMNS];           // predicted numbers in one zone of the photo, for sharp and soft detail

static void load_zone(int zone) {
  const uint16_t *h = LENS + (size_t)zone * SCORED * 2 * RINGS * COLUMNS;
  float *t = T[0][0][0];
  for (int i = 0; i < SCORED * 2 * RINGS * COLUMNS; i++) t[i] = from_half(h[i]);
}

#define GREEN_WEIGHT 16.f                           // best of 1.5 to 40 on photos with known distances
// See match() and sharpness() in light_depth.py. M: numbers of one patch, n: noise in each ring (powers, then matches)
// blocks: how many of the usual blocks the numbers come from, 1 for all of them
static DEPTH_HOT void match(const float *M, float n[RINGS][6], float blocks, float *score) {
  float signal[RINGS][3], tint[COARSE][2], w[COARSE][2], total[2] = {0, 0}, inv[RINGS][3], green[RINGS], v[RINGS];
  float V = 0, vt = 0, vtt = 0;
  for (int g = 0; g < RINGS; g++) {
    float clear[3], look[3];
    for (int s = 0; s < 3; s++) {
      signal[g][s] = M[g * 6 + s] - n[g][s];
      inv[g][s] = 1 / (n[g][s] * n[g][s]);
      if (s != 1 && g >= COARSE) continue;
      float c = signal[g][s] / n[g][s];
      clear[s] = c > .05f ? c : .05f;
      look[s] = fast_log(clear[s] * n[g][s]);
    }
    float q = 1 + 1 / clear[1];
    green[g] = look[1];
    const float dof = blocks * RING_DOF[g];
    v[g] = 1 / (2 * q * q / dof + STRAY * STRAY);
    V += v[g]; vt += v[g] * RING_TILT[g]; vtt += v[g] * RING_TILT[g] * RING_TILT[g];
    if (g < COARSE)
      for (int s = 0; s < 2; s++) {
        tint[g][s] = (look[2 * s] - look[1]) / 2;
        w[g][s] = dof / (2 / clear[2 * s] + 2 / clear[1] + .02f);
        total[s] += w[g][s];
      }
  }
  const float tt = vtt - vt * vt / V + 1 / (STEEP * STEEP);
  for (int d = 0; d < SCORED; d++) {
    // how much softer than the table the original must be, and how steep its texture
    float vf = 0, vs = 0, tf = 0, ts = 0, ff = 0, fs = 0, ss = 0;
    for (int g = 0; g < RINGS; g++) {
      float fade = T[d][1][g][GREEN] - T[d][0][g][GREEN], s = green[g] - T[d][0][g][GREEN], a = v[g] * fade, b = v[g] * s;
      vf += a; vs += b; tf += a * RING_TILT[g]; ts += b * RING_TILT[g];
      ff += a * fade; fs += a * s; ss += b * s;
    }
    tf -= vt * vf / V; ts -= vt * vs / V; ff += 1 - vf * vf / V; fs -= vf * vs / V; ss -= vs * vs / V;
    float soft = (fs - tf * ts / tt) / (ff - tf * tf / tt);
    if (depth_green_only) {                           // blur of one colour: the original is taken to be sharp
      const float r = ss - ts * ts / tt;
      score[d] = -GREEN_WEIGHT * r;
      continue;
    }
    soft = soft > 0 ? soft < 1 ? soft : 1 : 0;
    const float left = ts - soft * tf;
    float e[2], out = -1.5f * (ss - 2 * soft * fs + soft * soft * ff - left * left / tt);
    for (int s = 0; s < 2; s++) {
      float mean = 0;
      for (int g = 0; g < COARSE; g++) {
        const float a = T[d][0][g][RED_TINT + s];
        mean += (tint[g][s] - a - soft * (T[d][1][g][RED_TINT + s] - a)) * w[g][s];
      }
      mean = mean / total[s] * (LOOSE * LOOSE / (LOOSE * LOOSE + 1 / total[s]));
      mean = mean > 1.2f ? 1.2f : mean < -1.2f ? -1.2f : mean;
      out -= mean * mean * (2.5f / (LOOSE * LOOSE));
      e[s] = expf(mean);
    }
    const float tone[6] = {e[0] * e[0], 1, e[1] * e[1], e[0], e[0] * e[1], e[1]};
    for (int g = 0; g < RINGS; g++) {
      const float *m = M + g * 6, *t = T[d][0][g] + RATIOS, *t2 = T[d][1][g] + RATIOS, *z = n[g];
      float G[6], up = 0, down = 0, most = 0;
      G[1] = 1;
      for (int k = 0; k < 5; k++) { int c = k ? k + 1 : 0; G[c] = (t[k] + soft * (t2[k] - t[k])) * tone[c]; }
      for (int s = 0; s < 3; s++) {
        float q = G[s] * inv[g][s];
        up += q * signal[g][s];
        down += q * G[s];
      }
      float strength = up / down;
      if (!(strength > 1e-9f)) strength = 1e-9f;
      for (int k = 0; k < 3; k++) {                  // the best of three strengths
        float a = strength * (k == 0 ? .5f : k);
        float s0 = G[0] * a + z[0], s1 = a + z[1], s2 = G[2] * a + z[2];
        float s3 = G[3] * a + z[3], s4 = G[4] * a + z[4], s5 = G[5] * a + z[5];
        float c0 = s1 * s2 - s5 * s5, c1 = s0 * s2 - s4 * s4, c2 = s0 * s1 - s3 * s3;
        float c3 = s4 * s5 - s3 * s2, c4 = s3 * s5 - s4 * s1, c5 = s3 * s4 - s0 * s5;
        float det = s0 * c0 + s3 * c3 + s4 * c4;
        float l = -(m[0] * c0 + m[1] * c1 + m[2] * c2 + 2 * (m[3] * c3 + m[4] * c4 + m[5] * c5)) / det - fast_log(det);
        if (!k || l > most) most = l;
      }
      out += most * blocks * RING_DOF[g];
    }
    score[d] = out;
  }
}

static const float GRID_LAST = GRID_FIRST + (DISTANCES - 1) * GRID_STEP;
static float within_grid(float d) { return d < GRID_FIRST ? GRID_FIRST : d > GRID_LAST ? GRID_LAST : d; }

typedef struct { const float *numbers, *local, *mean; const uint8_t *burnt; depth_result *out; part on; int zone, odd; } half_zone;

// Every other row of patches in one zone
static void match_job(void *arg) {
  const half_zone *h = (const half_zone *)arg;
  const float *numbers = h->numbers, *local = h->local, *mean = h->mean;
  const uint8_t *burnt = h->burnt;
  depth_result *out = h->out;
  const int zone = h->zone;
  for (int r = h->on.r0 + h->odd; r < h->on.r1; r += 2)
      for (int c = h->on.c0; c < h->on.c1; c++) {
        if (h->on.half && ((r + c) & 1)) continue;
        if ((24 + r * HOP) / TILE * ZONES_X + (24 + c * HOP) / TILE != zone) continue;
        const int k = r * COLS + c;
        float M[NUMBERS], n[RINGS][6], few[SCORED], score[DISTANCES];
        const float *b = numbers + ((size_t)r * BLOCKS_X + c) * NUMBERS, *b2 = b + BLOCKS_X * NUMBERS;
        if (h->on.half) for (int i = 0; i < NUMBERS; i++) M[i] = (b[i] + b2[i + NUMBERS]) / 2;
        else for (int i = 0; i < NUMBERS; i++) M[i] = (b[i] + b[i + NUMBERS] + b2[i] + b2[i + NUMBERS]) / 4;
        const float *mid = local + 3 * k;
        float l[3], light = 0, level[3];
        for (int s = 0; s < 3; s++) { l[s] = mid[s] > .01f ? mid[s] : .01f; light += l[s] / mean[s] / 3; }
        for (int s = 0; s < 3; s++) level[s] = NOISE * (l[s] + FLOOR[s]) / (l[s] * l[s]) * light;
        for (int g = 0; g < RINGS; g++) {
          float extra = 0;
          for (int i = 0; i < 3; i++) extra += out->stripes[i] * out->stripes[i] * STRIPE_RING[i * RINGS + g];
          for (int s = 0; s < 6; s++) n[g][s] = extra + (s < 3 ? level[s] * GRAIN[g * 3 + s] : 0);
        }
        match(M, n, h->on.half ? .5f : 1, few);
        for (int d = 0; d < DISTANCES; d++) {
          score[d] = 0;
          for (int i = 0; i < SCORED; i++) score[d] += CURVE[d * SCORED + i] * few[i];
        }
        float top = score[0], near = -1e30f, sum = 0, D = 0, v = 0;
        for (int d = 1; d < DISTANCES; d++) if (score[d] > top) top = score[d];
        for (int d = DISTANCES - 5; d < DISTANCES; d++) if (score[d] > near) near = score[d];
        for (int d = 0; d < DISTANCES; d++) {
          score[d] = score[d] < top - 60 ? 0 : expf((score[d] - top) / 3);
          sum += score[d];
          D += score[d] * d;
        }
        D /= sum;
        for (int d = 0; d < DISTANCES; d++) v += score[d] * (d - D) * (d - D);
        float sd = GRID_STEP * sqrtf(v / sum + 1 / 12.f), high = mid[0] > mid[1] ? mid[0] : mid[1];
        if (mid[2] > high) high = mid[2];
        D = GRID_FIRST + GRID_STEP * D + FOCUS_OFFSET[k] * 1e-4f;
        D = within_grid(D + LINE_SLOPE * (D - 7.5f) + LINE_OFFSET);
        out->single[k] = D;
        out->sd[k] = sd;
        out->ok[k] = sd < .18f * D + .37f && mid[1] > .03f && high < .93f && near < top - 6 && !burnt[k];
      }
}

#define ZONE_OF(p) ((24 + (p) * HOP) / TILE)
static void single_patches(part on, const float *numbers, const float *local, const uint8_t *burnt, const float mean[3], depth_result *out) {
  static half_zone h[2];
  for (int zone = 0; zone < ZONES; zone++) {
    const int zy = zone / ZONES_X, zx = zone % ZONES_X;
    if (zy < ZONE_OF(on.r0) || zy > ZONE_OF(on.r1 - 1) || zx < ZONE_OF(on.c0) || zx > ZONE_OF(on.c1 - 1)) continue;
    load_zone(zone);
    for (int k = 0; k < 2; k++) h[k] = (half_zone){numbers, local, mean, burnt, out, on, zone, k};
    both(match_job, h, h + 1);
  }
}

// ---- step 3: sort patches into flat faces and smooth each face (surfaces.py) ----

#define FACES 16
#define PASSES 3
#define ROUNDS 12
#define UNIT 40
#define SHARE ((HOP / 28.f) * (HOP / 28.f))          // overlapping patches repeat each other
#define CAP 4.f
#define EDGE 60                                      // 1.5 x UNIT
#define BAND (2 * ROWS)

typedef struct { float a, y, x; } plane;             // height, change per patch down, change per patch right
static float height(const plane *p, int k) { return p->a + p->y * (k / COLS) + p->x * (k % COLS); }

// Marks every patch joined to `start` through patches where on[] == want. Returns how many; list holds them.
static int flood(const uint8_t *on, uint8_t want, uint8_t *seen, int16_t *list, int start, int corners) {
  int n = 0;
  list[n++] = (int16_t)start;
  seen[start] = 1;
  for (int i = 0; i < n; i++) {
    int r = list[i] / COLS, c = list[i] % COLS;
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) {
        int y = r + dy, x = c + dx, k = y * COLS + x;
        if ((!corners && dy && dx) || y < 0 || x < 0 || y >= ROWS || x >= COLS || seen[k] || on[k] != want) continue;
        seen[k] = 1;
        list[n++] = (int16_t)k;
      }
  }
  return n;
}

// Measured patches plus the holes among them; lone specks dropped
static int region(const uint8_t *ok, uint8_t *in, arena *a) {
  enum { PH = ROWS + 6, PW = COLS + 6 };
  uint8_t *p = take(a, PH * PW), *q = take(a, PH * PW), *seen = take(a, N);
  int16_t *list = take(a, N * sizeof *list);
  if (a->full) return -1;
  memset(p, 0, PH * PW);
  for (int k = 0; k < N; k++) p[(k / COLS + 3) * PW + k % COLS + 3] = ok[k];
  for (int step = 0; step < 4; step++) {             // grow twice, then shrink twice
    memset(q, 0, PH * PW);
    for (int y = 1; y < PH - 1; y++)
      for (int x = 1; x < PW - 1; x++) {
        const uint8_t *c = p + y * PW + x;
        int n = c[0] + c[1] + c[-1] + c[PW] + c[-PW];
        q[y * PW + x] = step < 2 ? n > 0 : n == 5;
      }
    uint8_t *t = p; p = q; q = t;
  }
  for (int k = 0; k < N; k++) in[k] = p[(k / COLS + 3) * PW + k % COLS + 3] | ok[k];
  memcpy(p, in, N);
  memset(seen, 0, N);
  for (int k = 0; k < N; k++) {
    if (p[k] || seen[k]) continue;
    int n = flood(p, 0, seen, list, k, 0), border = 0;
    for (int i = 0; i < n; i++) {
      int r = list[i] / COLS, c = list[i] % COLS;
      border |= !r || !c || r == ROWS - 1 || c == COLS - 1;
    }
    if (!border && n < 60) for (int i = 0; i < n; i++) in[list[i]] = 1;
  }
  memcpy(p, in, N);
  memset(seen, 0, N);
  for (int k = 0; k < N; k++) {
    if (!p[k] || seen[k]) continue;
    int n = flood(p, 1, seen, list, k, 1), good = 0;
    for (int i = 0; i < n; i++) good += ok[list[i]];
    if (good < 12) for (int i = 0; i < n; i++) in[list[i]] = 0;
  }
  return 0;
}

// Robust flat fit through the listed patches; strong tilts need evidence. Works around the middle of the
// patches, so 32-bit floats are precise enough. Tilt limits are per 20 patches, as in Python.
static plane flat_fit(const int16_t *list, int n, const float *D, const float *sure, float *scratch) {
  float my = 0, mx = 0;
  for (int i = 0; i < n; i++) { my += list[i] / COLS; mx += list[i] % COLS; scratch[i] = D[list[i]]; }
  my /= n; mx /= n;
  float a = median(scratch, n), by = 0, bx = 0;
  const float middle = a;
  a = 0;
  for (int round = 0; round < 8; round++) {
    float w0 = 1e-6f, wy = 0, wx = 0, yy = .3f, xx = .3f, xy = 0, d0 = 0, dy = 0, dx = 0;
    for (int i = 0; i < n; i++) {
      int k = list[i];
      float y = (k / COLS - my) / 20, x = (k % COLS - mx) / 20, d = D[k] - middle;
      float miss = (d - a - by * y - bx * x) * sure[k] * .5f, v = sure[k] * sure[k] / (1 + miss * miss);
      w0 += v; wy += v * y; wx += v * x;
      yy += v * y * y; xx += v * x * x; xy += v * x * y;
      d0 += v * d; dy += v * d * y; dx += v * d * x;
    }
    yy -= wy * wy / w0; xx -= wx * wx / w0; xy -= wy * wx / w0;
    dy -= wy * d0 / w0; dx -= wx * d0 / w0;
    float det = yy * xx - xy * xy;
    by = (dy * xx - dx * xy) / det;
    bx = (dx * yy - dy * xy) / det;
    a = (d0 - wy * by - wx * bx) / w0;
  }
  plane p = {middle + a - (by * my + bx * mx) / 20, by / 20, bx / 20};
  return p;
}

static float misfit(const plane *p, int k, const float *D, const float *sure) {
  float m = (D[k] - height(p, k)) * sure[k];
  m = m * m / 2;
  return SHARE * (m < CAP ? m : CAP);
}

typedef struct { const uint8_t *cost, *in; uint8_t *m; int faces, way, half; } letters;

// Messages in one direction, for the left or right half of the photo (going up or down) or the top or bottom half
// (going sideways): these halves do not depend on each other.
static DEPTH_HOT void pass_job(void *arg) {
  static const int from[4] = {-COLS, COLS, -1, 1};
  const letters *l = (const letters *)arg;
  const int k = l->way, faces = l->faces;
  const int r0 = k > 1 && l->half ? ROWS / 2 : 0, r1 = k > 1 && !l->half ? ROWS / 2 : ROWS;
  const int c0 = k < 2 && l->half ? COLS / 2 : 0, c1 = k < 2 && !l->half ? COLS / 2 : COLS;
  for (int i = r0; i < r1; i++)
    for (int j = c0; j < c1; j++) {                  // away from the sender, so it is still unchanged
      const int r = k == 0 ? ROWS - 1 - i : i, c = k == 2 ? COLS - 1 - j : j, to = r * COLS + c, of = to + from[k];
      if ((k == 0 && r == 0) || (k == 1 && r == ROWS - 1) || (k == 2 && c == 0) || (k == 3 && c == COLS - 1)) continue;
      uint8_t *o = l->m + ((size_t)k * N + to) * FACES;
      if (!l->in[of]) { for (int f = 0; f < faces; f++) o[f] = (uint8_t)((o[f] + 1) >> 1); continue; }
      const uint8_t *q[3], *own = l->cost + of * FACES;
      for (int j = 0, n = 0; j < 4; j++) if (j != (k ^ 1)) q[n++] = l->m + ((size_t)j * N + of) * FACES;
      int t[FACES], low = 1 << 20;
      for (int f = 0; f < faces; f++) {
        t[f] = own[f] + q[0][f] + q[1][f] + q[2][f];
        if (t[f] < low) low = t[f];
      }
      for (int f = 0; f < faces; f++) {
        int v = t[f] - low;
        o[f] = (uint8_t)((o[f] + (v < EDGE ? v : EDGE) + 1) >> 1);
      }
    }
}

// Sorts patches into faces by passing messages between neighbours, all in bytes. See _assign in surfaces.py.
static void assign(const uint8_t *cost, uint8_t *m, const uint8_t *in, int faces, uint8_t *face) {
  memset(m, 0, 4 * N * FACES);
  static letters l[2];
  for (int round = 0; round < ROUNDS; round++)
    for (int k = 0; k < 4; k++) {
      for (int h = 0; h < 2; h++) l[h] = (letters){cost, in, m, faces, k, h};
      both(pass_job, l, l + 1);
    }
  for (int i = 0; i < N; i++) {
    int low = 1 << 20;
    for (int f = 0; f < faces; f++) {
      int t = cost[i * FACES + f];
      for (int k = 0; k < 4; k++) t += m[((size_t)k * N + i) * FACES + f];
      if (t < low) { low = t; face[i] = (uint8_t)f; }
    }
  }
}

enum { GUESSES = 240 };
typedef struct {
  const float *D, *sure;                             // sure: 1 / noise
  const uint8_t *use;
  uint8_t *cost;
  plane *guess;
  float *gain;
  int (*window)[3], count, faces, odd;               // window: middle row, middle column, reach
  float scratch[13 * 13];
  int16_t list[13 * 13];
} guesswork;

// Planes through small windows and how much each alone explains; every other one
static void guess_job(void *arg) {
  guesswork *w = (guesswork *)arg;
  for (int g = w->odd; g < w->count; g += 2) {
    const int i = w->window[g][0], j = w->window[g][1], reach = w->window[g][2];
    int n = 0;
    for (int y = i - reach; y <= i + reach; y++)
      for (int x = j - reach; x <= j + reach; x++)
        if (y >= 0 && x >= 0 && y < ROWS && x < COLS && w->use[y * COLS + x]) w->list[n++] = (int16_t)(y * COLS + x);
    w->guess[g] = flat_fit(w->list, n, w->D, w->sure, w->scratch);
    float t = 0;
    for (int k = 0; k < N; k++) if (w->use[k]) { float c = SHARE * CAP - misfit(w->guess + g, k, w->D, w->sure); if (c > 0) t += c; }
    w->gain[g] = t;
  }
}

// Cost of every face for every other patch
static void cost_job(void *arg) {
  const guesswork *w = (const guesswork *)arg;
  for (int k = w->odd; k < N; k += 2)
    for (int f = 0; f < w->faces; f++) w->cost[k * FACES + f] = w->use[k] ? (uint8_t)(misfit(w->guess + f, k, w->D, w->sure) * UNIT + .5f) : 0;
}

static int sort_faces(const float *D, const float *sure, const uint8_t *use, const uint8_t *in, uint8_t *face, float *flat, arena *a) {
  plane *guess = take(a, GUESSES * sizeof *guess), P[FACES];
  float *gain = take(a, GUESSES * sizeof *gain), *now_cost = take(a, N * sizeof *now_cost), *scratch = take(a, N * sizeof *scratch);
  int16_t *list = take(a, N * sizeof *list);
  uint8_t *cost = take(a, N * FACES), *messages = take(a, 4 * N * FACES);
  int (*window)[3] = take(a, GUESSES * sizeof *window);
  guesswork *work = take(a, 2 * sizeof *work);
  if (a->full) return -1;
  int guesses = 0, faces = 0;
  for (int size = 7, least = 14; size <= 13; size += 6, least += 11)            // planes through small windows
    for (int i = 0; i < ROWS; i += size / 2)
      for (int j = 0; j < COLS; j += size / 2) {
        int n = 0;
        for (int y = i - size / 2; y <= i + size / 2; y++)
          for (int x = j - size / 2; x <= j + size / 2; x++) n += y >= 0 && x >= 0 && y < ROWS && x < COLS && use[y * COLS + x];
        if (n <= least || guesses == GUESSES) continue;
        window[guesses][0] = i; window[guesses][1] = j; window[guesses++][2] = size / 2;
      }
  if (!guesses) {
    int n = 0;
    for (int k = 0; k < N; k++) if (use[k]) scratch[n++] = D[k];
    float m = median(scratch, n);
    for (int k = 0; k < N; k++) { face[k] = 0; flat[k] = m; }
    return 0;
  }
  for (int h = 0; h < 2; h++) {
    guesswork *w = work + h;
    w->D = D; w->sure = sure; w->use = use; w->cost = cost; w->guess = guess; w->gain = gain; w->window = window; w->count = guesses; w->odd = h;
  }
  both(guess_job, work, work + 1);
  // The few planes that together explain the patches: always the one that lowers the total cost most
  for (int k = 0; k < N; k++) now_cost[k] = use[k] ? SHARE * CAP : 0;
  int first = 1, fresh = -1;                         // the guess whose gain is up to date; at first all are
  while (faces < FACES) {
    int g = 0;
    for (int i = 1; i < guesses; i++) if (gain[i] >= gain[g]) g = i;
    if (gain[g] < 0) break;                          // all taken
    if (!first && g != fresh) {
      float t = 0;
      for (int k = 0; k < N; k++) if (use[k]) { float c = now_cost[k] - misfit(guess + g, k, D, sure); if (c > 0) t += c; }
      gain[g] = t;
      fresh = g;
      continue;
    }
    if (faces && gain[g] < 1) break;
    P[faces++] = guess[g];
    gain[g] = -1;
    fresh = -1;
    first = 0;
    for (int k = 0; k < N; k++) if (use[k]) { float c = misfit(guess + g, k, D, sure); if (c < now_cost[k]) now_cost[k] = c; }
  }
  for (int pass = 0; pass < PASSES; pass++) {
    for (int h = 0; h < 2; h++) { work[h].guess = P; work[h].faces = faces; }
    both(cost_job, work, work + 1);
    assign(cost, messages, in, faces, face);
    if (pass == PASSES - 1) break;
    int kept = 0;
    plane next[FACES];
    for (int f = 0; f < faces; f++) {
      int n = 0;
      for (int k = 0; k < N; k++) if (use[k] && face[k] == f) list[n++] = (int16_t)k;
      if (n * SHARE >= 1.5f) next[kept++] = flat_fit(list, n, D, sure, scratch);
    }
    if (!kept) break;
    memcpy(P, next, kept * sizeof *P);
    faces = kept;
  }
  for (int k = 0; k < N; k++) flat[k] = height(P + face[k], k);
  return 0;
}

// Unknown number of patch k: down the short side first, which keeps the equations narrow
static int place(int k) { return k % COLS * ROWS + k / COLS; }

static void add_term(float *A, const int *k, const float *c, int n, float w) {
  for (int i = 0; i < n; i++)
    for (int j = 0; j < n; j++) {
      int p = place(k[i]), q = place(k[j]);
      if (q <= p) A[(size_t)p * (BAND + 1) + BAND + q - p] += w * c[i] * c[j];
    }
}

// Pull towards the flat faces. Any weaker and it drowns in the rounding of the stiff bends: no answer at all
#define HOLD 1e-2f

// Solves A x = b for a symmetric banded A, lower half stored row by row; the answer replaces b
static DEPTH_HOT void solve(float *A, float *b) {
  for (int i = 0; i < N; i++) {
    float *Li = A + (size_t)i * (BAND + 1) + BAND - i;             // Li[j] for column j
    int first = i > BAND ? i - BAND : 0;
    while (first < i && Li[first] == 0) first++;                   // zeros at the start stay zero
    for (int j = first; j <= i; j++) {
      const float *Lj = A + (size_t)j * (BAND + 1) + BAND - j;
      int k = j > BAND && j - BAND > first ? j - BAND : first;
      float t = Li[j];
      float t1 = 0, t2 = 0, t3 = 0;                  // four sums side by side, so none waits for the one before
      for (; k + 3 < j; k += 4) {
        t -= Li[k] * Lj[k]; t1 -= Li[k + 1] * Lj[k + 1];
        t2 -= Li[k + 2] * Lj[k + 2]; t3 -= Li[k + 3] * Lj[k + 3];
      }
      t += t1 + t2 + t3;
      for (; k < j; k++) t -= Li[k] * Lj[k];
      Li[j] = j < i ? t * Lj[j] : 1 / sqrtf(t);                    // the diagonal holds its inverse
    }
    float t = b[i];
    for (int k = first; k < i; k++) t -= Li[k] * b[k];
    b[i] = t * Li[i];
  }
  for (int i = N - 1; i >= 0; i--) {
    const float *Li = A + (size_t)i * (BAND + 1) + BAND - i;
    b[i] *= Li[i];
    for (int k = i > BAND ? i - BAND : 0; k < i; k++) b[k] -= Li[k] * b[i];
  }
}

// Drops patches with fewer than 4 of their neighbours (mirrored at the borders) in the area: thin tails
static void company(uint8_t *in, uint8_t *old) {
  memcpy(old, in, N);
  for (int k = 0; k < N; k++) {
    int n = 0;
    for (int dy = -1; dy <= 1; dy++)
      for (int dx = -1; dx <= 1; dx++) n += old[mirror(k / COLS + dy, ROWS) * COLS + mirror(k % COLS + dx, COLS)];
    in[k] = old[k] && n > 4;
  }
}

static int smooth(depth_result *out, int rounds, arena *a) {
  const float *D = out->single, *sd = out->sd;
  uint8_t *in = out->valid, *use = take(a, N), *face = take(a, N), *cut = take(a, N);
  float *s = take(a, N * sizeof *s), *flat = take(a, N * sizeof *flat), *x = take(a, N * sizeof *x);
  if (a->full) return -1;
  size_t mark = a->used;
  if (region(out->ok, in, a)) return -1;
  company(in, use);
  company(in, use);
  a->used = mark;
  int used = 0;
  for (int k = 0; k < N; k++) used += use[k] = out->ok[k] && in[k];
  if (used < 12) {
    for (int k = 0; k < N; k++) { in[k] = use[k]; out->cm[k] = 100 * (1 / D[k] - INSIDE); }
    return 0;
  }
  // how much larger the scatter between neighbours is than the stated sd
  int n = 0;
  for (int k = 0; k < N; k++) {
    if (!use[k]) continue;
    float v[25];
    int m = 0;
    for (int dy = -2; dy <= 2; dy++)
      for (int dx = -2; dx <= 2; dx++) {
        int r = k / COLS + dy, c = k % COLS + dx;
        if (r >= 0 && c >= 0 && r < ROWS && c < COLS && use[r * COLS + c]) v[m++] = D[r * COLS + c];
      }
    x[n++] = fabsf(D[k] - median(v, m)) / sd[k];
  }
  float scatter = 1.1f * median(x, n) / .67f;
  if (scatter < 1) scatter = 1;
  for (int k = n = 0; k < N; k++) {
    s[k] = sqrtf(sd[k] * sd[k] * scatter * scatter + .01f);
    if (use[k]) x[n++] = s[k];
  }
  float jump = 4 * median(x, n);
  if (jump < .4f) jump = .4f;
  for (int k = 0; k < N; k++) s[k] = 1 / s[k];
  if (sort_faces(D, s, use, in, face, flat, a)) return -1;
  a->used = mark;
  for (int k = 0; k < N; k++) {                      // bit 1: cut to the right, bit 2: cut below
    int r = k % COLS < COLS - 1 && face[k] != face[k + 1] && fabsf(flat[k] - flat[k + 1]) > jump;
    int b = k / COLS < ROWS - 1 && face[k] != face[k + COLS] && fabsf(flat[k] - flat[k + COLS]) > jump;
    cut[k] = (uint8_t)(r | b << 1);
    x[k] = flat[k];
    s[k] = sqrtf(sd[k] * sd[k] + .09f);
  }
  float *A = take(a, (size_t)N * (BAND + 1) * sizeof *A), *b = take(a, N * sizeof *b);
  if (a->full) return -1;
  const float bend = 30 * (12.f / HOP) * (12.f / HOP);
  static const float two[3] = {1, -2, 1}, twist[4] = {1.4142136f, -1.4142136f, -1.4142136f, 1.4142136f};
  float forgiving = 3;                               // start forgiving, then strict
  for (int round = 0; round < rounds; round++, forgiving *= .75f) {
    memset(A, 0, (size_t)N * (BAND + 1) * sizeof *A);
    for (int k = 0; k < N; k++) {
      float vote = 0;
      if (use[k]) {
        float w = (x[k] - D[k]) / (.7f / .3f * s[k] * (forgiving > 1 ? forgiving : 1));
        vote = 1 / (s[k] * s[k] * (1 + w * w));
      }
      A[(size_t)place(k) * (BAND + 1) + BAND] += vote + HOLD;
      b[place(k)] = vote * D[k] + HOLD * flat[k];
      if (!in[k]) continue;
      for (int way = 0; way < 2; way++) {            // bends to the right, then downwards
        int d = way ? COLS : 1, left = way ? ROWS - 1 - k / COLS : COLS - 1 - k % COLS, bit = 1 << way;
        if (left < 2 || !in[k + d] || !in[k + 2 * d] || (cut[k] | cut[k + d]) & bit) continue;
        const int id[3] = {k, k + d, k + 2 * d};
        float t = fabsf(x[k] - 2 * x[k + d] + x[k + 2 * d]);
        add_term(A, id, two, 3, bend / ((t > .01f ? t : .01f) * (1 + t / .1f)));
      }
      if (k % COLS < COLS - 1 && k / COLS < ROWS - 1 && in[k + 1] && in[k + COLS] && in[k + COLS + 1] &&
          !((cut[k] | cut[k + COLS]) & 1) && !((cut[k] | cut[k + 1]) & 2)) {
        int id[4] = {k, k + 1, k + COLS, k + COLS + 1};
        float t = 1.4142136f * fabsf(x[k] - x[k + 1] - x[k + COLS] + x[k + COLS + 1]);
        add_term(A, id, twist, 4, bend / ((t > .01f ? t : .01f) * (1 + t / .1f)));
      }
    }
    solve(A, b);
    for (int k = 0; k < N; k++) x[k] = b[place(k)];
  }
  for (int k = 0; k < N; k++) out->cm[k] = 100 * (1 / within_grid(x[k]) - INSIDE);
  return 0;
}

int depth_run(depth_rows rows, void *from, int apart, const float mean[3], int rounds, void *mem, size_t size, depth_result *out) {
  arena a = {(uint8_t *)mem, 0, size, 0, 0};
  uint32_t t0 = now();
  prepare(apart);
  float *numbers = take(&a, (size_t)BLOCKS_Y * BLOCKS_X * NUMBERS * sizeof *numbers), *local = take(&a, N * 3 * sizeof *local);
  uint8_t *burnt = take(&a, N);
  if (a.full) return -1;
  size_t mark = a.used;
  const part all = {0, 0, ROWS, COLS, 0};
  if (read_photo(rows, from, all, 1, mean, &a, numbers, local, burnt, out->stripes)) return -1;
  a.used = mark;
  uint32_t t1 = now();
  single_patches(all, numbers, local, burnt, mean, out);
  uint32_t t2 = now();
  a.used = 0;
  if (smooth(out, rounds, &a)) return -1;
  out->ms[0] = t1 - t0; out->ms[1] = t2 - t1; out->ms[2] = now() - t2;
  out->memory = a.most;
  return 0;
}

// ---- one answer for one area ----

#define MIDDLE 1.5f                                  // how much the middle of the area counts for more
#define UPRIGHT 3.f                                  // how much evidence a tilt needs
#define LAST_CM 28.f

// Flat surface (in 1/distance) through the patches of the area: the one that most of them agree on, the middle counting more
static void fit_area(part on, const depth_result *in, depth_reading *o, float *off) {
  const float my = (on.r0 + on.r1 - 1) / 2.f, mx = (on.c0 + on.c1 - 1) / 2.f, step = HOP / 400.f;
  const float wide = (on.c1 - on.c0) / 2.f, high = (on.r1 - on.r0) / 2.f;
  int n = 0, close = 0;
  for (int r = on.r0; r < on.r1; r++) for (int c = on.c0; c < on.c1; c++) if (in->ok[r * COLS + c]) off[n++] = in->single[r * COLS + c];
  o->found = 0;
  o->cm = o->plus_minus = o->tilt_x = o->tilt_y = o->share = 0;
  const int area = (on.r1 - on.r0) * (on.c1 - on.c0) / (on.half ? 2 : 1);
  if (n < 8 || n * 6 < area) return;
  float from[5], best[3] = {0, 0, 0}, most = -1;
  for (int q = 0; q < 5; q++) from[q] = kth(off, n, (int)((.1f + .2f * q) * (n - 1)));
  for (int q = 0; q < 5; q++) {
    float p[3] = {from[q], 0, 0}, votes = 0;
    for (int round = 0; round <= 12; round++) {
      float a = 1e-6f, b = 0, c = 0, d = UPRIGHT, e = 0, f = UPRIGHT, u = 0, v = 0, w = 0;
      for (int r = on.r0; r < on.r1; r++)
        for (int k = r * COLS + on.c0, i = on.c0; i < on.c1; i++, k++) {
          if (!in->ok[k]) continue;
          const float D = in->single[k], y = (r - my) * step, x = (i - mx) * step, ry = (r - my) / high, rx = (i - mx) / wide;
          const float var = in->sd[k] * in->sd[k] + .0225f + .0009f * D * D, t = D - p[0] - p[1] * y - p[2] * x, z = t * t / var;
          const float mid = 1 / (1 + MIDDLE * (ry * ry + rx * rx));
          if (round == 12) { if (z < 4) votes += mid * (1 - z / 4); continue; }
          float g = 1 + z / 2.25f;
          g = mid / (var * g * g);
          a += g; b += g * y; c += g * x; d += g * y * y; e += g * y * x; f += g * x * x;
          u += g * D; v += g * D * y; w += g * D * x;
        }
      if (round == 12) break;
      const float A = d * f - e * e, B = c * e - b * f, C = b * e - c * d, det = a * A + b * B + c * C;
      p[0] = (u * A + v * B + w * C) / det;
      p[1] = (u * B + v * (a * f - c * c) + w * (b * c - a * e)) / det;
      p[2] = (u * C + v * (b * c - a * e) + w * (a * d - b * b)) / det;
    }
    if (votes > most) { most = votes; memcpy(best, p, sizeof best); }
  }
  for (int r = on.r0; r < on.r1; r++)
    for (int c = on.c0; c < on.c1; c++) {
      const int k = r * COLS + c;
      const float D = in->single[k], t = fabsf(D - best[0] - best[1] * (r - my) * step - best[2] * (c - mx) * step);
      if (in->ok[k] && t * t < 4 * (in->sd[k] * in->sd[k] + .0225f + .0009f * D * D)) off[close++] = t;
    }
  o->share = (float)close / area;
  if (close < 8 || o->share < .15f) return;
  const float D = within_grid(best[0]), scatter = 1.48f * median(off, close) / D;
  o->cm = 100 * (1 / D - INSIDE);
  o->plus_minus = 1.64f * o->cm * sqrtf(.03f * .03f + .25f * scatter * scatter);
  // 1/distance over the photo is the surface's own direction, seen from the lens
  const float gx = best[2] * (FOCAL / 400.f), gy = best[1] * (FOCAL / 400.f);
  const float ahead = D - gx * (24 + mx * HOP - IMG_W / 2) / FOCAL - gy * (24 + my * HOP - IMG_H / 2) / FOCAL;
  o->tilt_x = 57.29578f * atan2f(gx, ahead);
  o->tilt_y = 57.29578f * atan2f(gy, ahead);
  o->found = o->cm > LAST_CM ? 2 : 1;
}

// ---- light smoothing for live maps: around every patch the flat surface that its neighbours agree on ----

#define REACH 3
typedef struct { part on; depth_result *out; const float *var; int odd; } light_job;
#define INSIDE_AREA(on, r, c) ((r) >= (on).r0 && (c) >= (on).c0 && (r) < (on).r1 && (c) < (on).c1)

static void light_rows(void *arg) {
  const light_job *j = (const light_job *)arg;
  const part on = j->on;
  depth_result *out = j->out;
  for (int r = on.r0 + j->odd; r < on.r1; r += 2)
    for (int c = on.c0; c < on.c1; c++) {
      enum { MOST = (2 * REACH + 1) * (2 * REACH + 1) };
      float D[MOST], sure[MOST], y[MOST], x[MOST], order[MOST];
      int n = 0, close = 0, possible = 0;
      for (int dy = -REACH; dy <= REACH; dy++)
        for (int dx = -REACH; dx <= REACH; dx++) {
          const int v = r + dy, u = c + dx, k = v * COLS + u, d2 = dy * dy + dx * dx;
          if (!INSIDE_AREA(on, v, u)) continue;
          possible += d2 <= REACH * REACH + REACH && !(on.half && ((v + u) & 1));
          if (!out->ok[k]) continue;
          D[n] = out->single[k];
          sure[n] = 1 / j->var[k];
          y[n] = dy; x[n] = dx;
          order[n] = D[n];
          n++;
          close += d2 <= REACH * REACH + REACH;
        }
      const int k = r * COLS + c;
      out->valid[k] = n >= 8 && close >= 5 && close * 3 >= possible;                 // a third of the patches nearby
      if (!out->valid[k]) continue;
      float a0 = median(order, n), ay = 0, ax = 0;
      for (int round = 0; round < 4; round++) {
        float a = 1e-6f, b = 0, e = 0, d = 20, g = 0, f = 20, u = 0, v = 0, w = 0;
        for (int i = 0; i < n; i++) {
          const float t = D[i] - a0 - ay * y[i] - ax * x[i], z = 1 + t * t * sure[i] * (1 / 2.25f);
          const float q = sure[i] / (z * z * (1 + (1.5f / (REACH * REACH)) * (y[i] * y[i] + x[i] * x[i])));
          a += q; b += q * y[i]; e += q * x[i]; d += q * y[i] * y[i]; g += q * y[i] * x[i]; f += q * x[i] * x[i];
          u += q * D[i]; v += q * D[i] * y[i]; w += q * D[i] * x[i];
        }
        const float A = d * f - g * g, B = e * g - b * f, C = b * g - e * d, det = 1 / (a * A + b * B + e * C);
        a0 = (u * A + v * B + w * C) * det;
        ay = (u * B + v * (a * f - e * e) + w * (b * e - a * g)) * det;
        ax = (u * C + v * (b * e - a * g) + w * (a * d - b * b)) * det;
      }
      out->cm[k] = 100 * (1 / within_grid(a0) - INSIDE);
    }
}

// A patch at the border of an object also sees detail beside its middle, so maps reach too far. This takes away, from
// outside, up to two patches without detail of their own. Plain spots inside an object stay.
static void trim(part on, depth_result *out, uint8_t *old) {
  uint8_t *outside = old + N;                        // unmeasured and joined to the border of the area: not a hole in an object
  memset(outside, 0, N);
  for (int more = 1; more;) {
    more = 0;
    for (int i = 0; i < 2 * N; i++) {                // forwards, then backwards
      const int k = i < N ? i : 2 * N - 1 - i, r = k / COLS, c = k % COLS;
      if (outside[k] || out->valid[k] || !INSIDE_AREA(on, r, c)) continue;
      if (r == on.r0 || c == on.c0 || r == on.r1 - 1 || c == on.c1 - 1 ||
          outside[k - COLS] || outside[k + COLS] || outside[k - 1] || outside[k + 1]) outside[k] = more = 1;
    }
  }
  for (int round = 0; round < 3; round++) {
    memcpy(old, out->valid, N);
    for (int r = on.r0; r < on.r1; r++)
      for (int c = on.c0; c < on.c1; c++) {
        const int k = r * COLS + c;
        int near = 0, there = 0, edge = 0;
        static const int dy[4] = {-1, 1, 0, 0}, dx[4] = {0, 0, -1, 1};
        for (int i = 0; i < 4; i++) if (INSIDE_AREA(on, r + dy[i], c + dx[i])) {
          const int o = k + dy[i] * COLS + dx[i];
          there++; near += old[o]; edge += outside[o];
        }
        if (round == 2) { if (old[k] && near < 2 && there > 2) out->valid[k] = 0; continue; }         // crumbs
        if (!old[k] || !edge) continue;
        float most = 0;
        for (int i = 0; i < 9; i++) { const float v = rough[r + i / 3][c + i % 3]; if (v > most) most = v; }
        const float own = rough[r + 1][c + 1];
        if (!(own > 0 && own > .2f * .2f * most)) out->valid[k] = 0;
      }
    for (int k = 0; k < N; k++) if (old[k] && !out->valid[k]) outside[k] = 1;
  }
}

static void smooth_lightly(part on, depth_result *out, float *var) {
  static light_job j[2];
  for (int k = 0; k < N; k++) if (out->ok[k]) var[k] = out->sd[k] * out->sd[k] + .0225f + .0009f * out->single[k] * out->single[k];
  memset(out->valid, 0, N);
  for (int i = 0; i < 2; i++) j[i] = (light_job){on, out, var, i};
  both(light_rows, j, j + 1);
  if (on.half) trim(on, out, (uint8_t *)var);
}

int depth_look(depth_rows rows, void *from, int apart, const float mean[3], const int32_t area[4], int how, void *mem, size_t size,
               depth_result *out, depth_reading *answer) {
  arena a = {(uint8_t *)mem, 0, size, 0, 0};
  part on = {area[0], area[1], area[0] + area[2], area[1] + area[3], how & DEPTH_HALF};
  if (on.r0 < 0) on.r0 = 0;
  if (on.c0 < 0) on.c0 = 0;
  if (on.r1 > ROWS) on.r1 = ROWS;
  if (on.c1 > COLS) on.c1 = COLS;
  if (on.r1 <= on.r0 || on.c1 <= on.c0) return -2;
  uint32_t t0 = now();
  prepare(apart);
  float *numbers = take(&a, (size_t)BLOCKS_Y * BLOCKS_X * NUMBERS * sizeof *numbers), *local = take(&a, N * 3 * sizeof *local);
  float *scratch = take(&a, N * sizeof *scratch);
  uint8_t *burnt = take(&a, N);
  if (a.full || read_photo(rows, from, on, !(how & DEPTH_SAME_LAMPS), mean, &a, numbers, local, burnt, out->stripes)) return -1;
  if (depth_photo_done) depth_photo_done();
  memset(out->ok, 0, N);
  uint32_t t1 = now();
  single_patches(on, numbers, local, burnt, mean, out);
  uint32_t t2 = now();
  fit_area(on, out, answer, scratch);
  if (how & DEPTH_MAP) smooth_lightly(on, out, scratch);
  answer->area[0] = on.r0; answer->area[1] = on.c0; answer->area[2] = on.r1 - on.r0; answer->area[3] = on.c1 - on.c0;
  memcpy(answer->stripes, out->stripes, sizeof answer->stripes);
  answer->ms[0] = t1 - t0; answer->ms[1] = t2 - t1; answer->ms[2] = now() - t2;
  return 0;
}
