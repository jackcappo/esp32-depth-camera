// Capture firmware for chroma-depth: RAW Bayer frames from an OV2640 over USB serial.
//
// The sensor's processed output mixes and smears colours, so it is bypassed. The camera
// driver has no raw mode, but it only checks byte counts: it is told to expect 1280x720
// RGB565 (1843200 bytes) and the sensor is then switched to raw, 1600 one-byte pixels per
// line. The driver keeps the first 1152 lines and ignores the overflow.
//
// Commands, one per line:
//   INFO            sensor and memory details
//   SET name value  exposure (lines, 1-1200), gain (0-30, analogue), led (flash, 0-255) or auto (0/1, see keepExposed)
//   STAT            p95, mean, clipped fraction for the 4 Bayer positions of one frame
//   VIEW            quick 200x144 RGB preview (uint8), sent like CAP
//   CAP n           sum of n frames (1-64); uint8 when n=1, otherwise uint16
//   DEPTH [raw]     takes a frame and works out distances on the board: a depth_result (depth.h), then the
//                   preview of that same frame, then with "raw" the frame itself
//   DEPTH sent      the same for a raw frame that the PC sends: 4096 bytes at a time, each answered with '+'
//   LOOK x y w h    distance to the surface in the middle of that part of the photo (pixels of 800 x 576; without
//                   numbers: the middle), as one line of text; "LOOK sent x y w h" for a frame from the PC (then also its depth_result):
//                   #LOOK found cm plus_minus tilt_x tilt_y share x y w h ms_wait ms_work  (see depth_reading in depth.h)
//                   "LOOK show x y w h" sends the preview of that frame afterwards
//   WATCH x y w h   the same line again and again, about 1.3 s apart, until anything is sent; here ms_wait is how long
//                   ago the frame was begun when the line is sent
//   LIVE x y w h    like WATCH, and after each line, unasked: the lightly smoothed map (34 x 48 uint16, 1/100 cm, 0 = could
//                   not tell), the green picture (144 x 200 bytes) and their CRC-32
//   SET green 1     DEPTH, LOOK and LIVE use only how blurred green is; for comparison
//   LOAD / UNLOAD   keep one frame from the PC for all "sent" commands that follow / back to the camera
//   PROBE           measured frame time, lines per frame and bytes per line
//   REG / WREG a v  dump / write sensor registers (bank 1 at 256+), for debugging
// Replies are a line starting with '#', followed by binary data for CAP (see sendBand).
#include <Arduino.h>
#include "esp_camera.h"
#include "rom/crc.h"
#include "driver/pcnt.h"
#include "depth.h"

SET_LOOP_TASK_STACK_SIZE(16 * 1024);

static const int W = 1600, H = 1152;
static const size_t FRAME = (size_t)W * H;
static camera_fb_t *held = nullptr;   // kept while sending, so the driver stays quiet

static bool startCamera() {
  camera_config_t c = {};
  c.ledc_channel = LEDC_CHANNEL_0; c.ledc_timer = LEDC_TIMER_0;
  // AI-Thinker ESP32-CAM pin map
  c.pin_pwdn = 32; c.pin_reset = -1; c.pin_xclk = 0;
  c.pin_sccb_sda = 26; c.pin_sccb_scl = 27;
  c.pin_d7 = 35; c.pin_d6 = 34; c.pin_d5 = 39; c.pin_d4 = 36;
  c.pin_d3 = 21; c.pin_d2 = 19; c.pin_d1 = 18; c.pin_d0 = 5;
  c.pin_vsync = 25; c.pin_href = 23; c.pin_pclk = 22;
  c.xclk_freq_hz = 10000000;     // slow clock: PSRAM keeps up without tearing
  c.pixel_format = PIXFORMAT_RGB565;
  c.frame_size = FRAMESIZE_HD;
  c.fb_count = 1;
  c.fb_location = CAMERA_FB_IN_PSRAM;
  c.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  esp_err_t e = ESP_FAIL;
  for (int i = 0; i < 5; i++) {  // an ESP32 reset leaves the sensor powered, so cycle it
    pinMode(32, OUTPUT);
    digitalWrite(32, HIGH); delay(150);
    digitalWrite(32, LOW); delay(150);
    e = esp_camera_init(&c);
    if (e == ESP_OK) return true;
    Serial.printf("#WARN camera init 0x%x, attempt %d\n", e, i + 1);
    esp_camera_deinit();
  }
  return false;
}

static int64_t changed = 0;           // when a setting was last changed, microseconds
static int exposure = 100;            // in lines
static bool automatic = false;        // WATCH and LIVE keep the exposure right by themselves (SET auto 1)

static int applySetting(const String &n, int v) {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return -1;
  if (n == "auto") { automatic = v; return 0; }
  changed = esp_timer_get_time();
  if (n == "exposure") exposure = v;
  if (n == "exposure") return s->set_aec_value(s, v);
  if (n == "gain") return s->set_agc_gain(s, v);
  if (n == "green") { depth_green_only = v; return 0; }     // see depth.h
  if (n == "led") {                     // flash LED, 0-255. Timer 2: the camera's clock comes from timer 0
    static bool ready = false;
    if (!ready) { ledcSetup(4, 20000, 8); ledcAttachPin(4, 4); ready = true; }
    ledcWrite(4, constrain(v, 0, 255));
    return 0;
  }
  return -2;
}

static void lockEverything() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) return;
  s->set_exposure_ctrl(s, 0); s->set_aec2(s, 0); s->set_gain_ctrl(s, 0);
  s->set_reg(s, 0x05, 0xff, 0x01);   // R_BYPASS: skip the image processor
  s->set_reg(s, 0xDA, 0xff, 0x04);   // IMAGE_MODE: raw
  s->set_reg(s, 0x115, 0x02, 0x02);  // COM10: VSYNC is upside down when bypassed; flip it
  s->set_reg(s, 0x111, 0xff, 0x03);  // CLKRC: 0.64 s per frame
  applySetting("exposure", 100);
  applySetting("gain", 0);
}

static bool kept = false;             // LOAD: the frame in `held` came from the PC and stays

static void release() {
  if (kept) return;
  if (held) esp_camera_fb_return(held);
  held = nullptr;
}

// Next good frame, left in `held`
static bool grab() {
  if (kept) return true;
  for (int tries = 0; tries < 10; tries++) {
    release();
    held = esp_camera_fb_get();
    if (held && held->len == FRAME) return true;
  }
  Serial.println("#ERR camera stopped delivering frames");
  return false;
}

// A frame begun after now, and at least three frames after the last change of settings, which takes that long to work
static bool grabFresh() {
  if (kept) return true;
  const int64_t from = max(esp_timer_get_time(), changed + 1950000);
  for (int tries = 0; tries < 5; tries++) {
    if (!grab()) return false;
    if ((int64_t)held->timestamp.tv_sec * 1000000 + held->timestamp.tv_usec >= from) return true;
  }
  return true;
}

// The PC pulls each band in chunks ("G offset length") and can ask again for any chunk
// that arrives damaged; "N" moves on to the next band.
static bool sendBand(int band, const uint8_t *data, size_t len) {
  Serial.printf("#BAND %d %u\n", band, (unsigned)len);
  for (uint32_t last = millis(); millis() - last < 10000;) {
    if (!Serial.available()) { delay(1); continue; }
    String q = Serial.readStringUntil('\n');
    last = millis();
    if (q.startsWith("N")) return true;
    unsigned off, n;
    if (sscanf(q.c_str(), "G %u %u", &off, &n) != 2 || n > len || off > len - n) continue;
    uint32_t crc = crc32_le(0, data + off, n);
    Serial.write(data + off, n);
    Serial.write((uint8_t *)&crc, 4);
  }
  return false;
}

static void capture(int n) {
  if (!grabFresh()) return;
  if (n == 1) {
    Serial.printf("#CAP %d %d 1 %u\n", W, H, (unsigned)FRAME);
    sendBand(0, held->buf, FRAME);
    return;
  }
  // Memory holds the sum of half a frame, so the halves are averaged one after the other
  const size_t half = FRAME / 2;
  uint16_t *acc = (uint16_t *)ps_malloc(half * 2);
  if (!acc) { Serial.println("#ERR no memory"); return; }
  Serial.printf("#CAP %d %d %d %u\n", W, H, n, (unsigned)(FRAME * 2));
  for (int part = 0; part < 2; part++) {
    memset(acc, 0, half * 2);
    for (int f = 0; f < n; f++) {
      if (!grab()) { free(acc); return; }
      const uint8_t *p = held->buf + part * half;
      for (size_t i = 0; i < half; i++) acc[i] += p[i];
    }
    if (!sendBand(part, (uint8_t *)acc, half * 2)) break;
  }
  free(acc);                                // the depth map needs the room
}

static const int SMALL_W = W / 8, SMALL_H = H / 8, SMALL = SMALL_W * SMALL_H * 3;

// Small RGB copy of the held frame
static uint8_t *preview() {
  static uint8_t *small = nullptr;
  if (!small) small = (uint8_t *)ps_malloc(SMALL);
  if (!small) { Serial.println("#ERR no memory"); return nullptr; }
  uint8_t *o = small;
  for (int y = 0; y < H; y += 8)
    for (int x = 0; x < W; x += 8) {        // average 4 of the 16 Bayer cells in each 8x8 block
      unsigned r = 0, g = 0, b = 0;
      for (int j = 0; j < 8; j += 4) {
        const uint8_t *p = held->buf + (size_t)(y + j) * W + x, *q = p + W;
        for (int i = 0; i < 8; i += 4) { b += p[i]; g += p[i + 1] + q[i]; r += q[i + 1]; }
      }
      *o++ = r / 4; *o++ = g / 8; *o++ = b / 4;
    }
  return small;
}

// The green pixels alone, a third of the bytes
static void greenPicture(uint8_t *o) {
  for (int y = 0; y < H; y += 8)
    for (int x = 0; x < W; x += 8) {
      const uint8_t *p = held->buf + (size_t)(y + 4) * W + x;       // one row: reading the photo is what takes time
      *o++ = (p[1] + p[3] + p[5] + p[7]) / 4;
    }
}

static void view() {
  if (!grab()) return;
  uint8_t *small = preview();
  if (!small) return;
  release();                                // the next frame is exposed while this one is sent
  Serial.printf("#VIEW %d %d 1 %d\n", SMALL_W, SMALL_H, SMALL);
  sendBand(0, small, SMALL);
}

static uint32_t clockMs() { return millis(); }

// The second processor core takes half of the work
static TaskHandle_t helper = nullptr;
static SemaphoreHandle_t jobDone = nullptr;
static void (*jobCode)(void *) = nullptr;
static void *jobArg = nullptr;
static bool jobRunning = false;

static void helperLoop(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    jobCode(jobArg);
    xSemaphoreGive(jobDone);
  }
}
static void startJob(void (*job)(void *), void *arg) {
  jobCode = job; jobArg = arg; jobRunning = true;
  xTaskNotifyGive(helper);
}
static void waitJob() {
  if (jobRunning) xSemaphoreTake(jobDone, portMAX_DELAY);
  jobRunning = false;
}

// A frame from the PC takes the place of the camera's, for tests with known photos
static bool receive() {
  if (kept) { Serial.println("#SEND kept"); return true; }
  Serial.println("#SEND");
  for (size_t at = 0; at < FRAME; at += 4096) {
    if (Serial.readBytes(held->buf + at, min((size_t)4096, FRAME - at)) != min((size_t)4096, FRAME - at)) return false;
    Serial.write('+');
  }
  return true;
}

// Room to work in, and the second core; false if there is no memory. Give back with workDone()
static const size_t ROOM = 1000000;
static void *work = nullptr;
static bool workRoom() {
  work = ps_malloc(ROOM);
  if (!work) { Serial.println("#ERR no memory"); return false; }
  if (!helper) {
    jobDone = xSemaphoreCreateBinary();
    xTaskCreatePinnedToCore(helperLoop, "depth", 8192, nullptr, 1, &helper, 0);
    depth_clock = clockMs; depth_start = startJob; depth_wait = waitJob;
  }
  depth_quick = heap_caps_malloc(DEPTH_QUICK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);     // works without, but slower
  return true;
}
static void workDone() {
  free(depth_quick);
  free(work);
}

static depth_result result;

// LIVE sends its answers from the second core, so that the next photo is worked on meanwhile
static const size_t PACKET = DEPTH_PATCHES * 2 + SMALL_W * SMALL_H + 4;
static uint8_t *packets[2];
static char packetLine[200];
static uint8_t *sending;
static size_t sendingSize;                  // with the CRC at the end
static volatile uint32_t sendingTook = 0;
static TaskHandle_t sender = nullptr;
static SemaphoreHandle_t sent_all;           // free while nothing is being sent
static void senderLoop(void *) {
  for (;;) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    const uint32_t from = millis(), crc = crc32_le(0, sending, sendingSize - 4);
    memcpy(sending + sendingSize - 4, &crc, 4);
    Serial.print(packetLine);
    Serial.write(sending, sendingSize);
    sendingTook = millis() - from;
    xSemaphoreGive(sent_all);
  }
}
static bool senderStarted() {
  if (!sender) {
    sent_all = xSemaphoreCreateBinary();
    xSemaphoreGive(sent_all);
    xTaskCreatePinnedToCore(senderLoop, "send", 3072, nullptr, 2, &sender, 0);
  }
  return sender != nullptr;
}
static bool senderReady() {
  for (auto &p : packets) if (!p && !(p = (uint8_t *)ps_malloc(PACKET))) return false;
  return senderStarted();
}

// Steers the exposure by what is in the area: the brightest colour should come close to full, but not burn out
static void keepExposed(int x0, int y0, int w, int h) {
  if ((int64_t)held->timestamp.tv_sec * 1000000 + held->timestamp.tv_usec < changed + 1950000) return;    // begun too early
  static uint16_t count[3][256];
  memset(count, 0, sizeof count);
  int n = 0;
  const int step = h > 300 ? 22 : 10;
  for (int y = 2 * y0; y < 2 * (y0 + h); y += step) {
    const uint8_t *p = held->buf + (size_t)y * W, *q = p + W;
    for (int x = 2 * x0; x < 2 * (x0 + w); x += 4, n++) { count[2][p[x]]++; count[1][p[x + 1]]++; count[0][q[x + 1]]++; }
  }
  float most = 0, peak = 0;
  for (auto &c : count) {
    int v = 255, above = c[255];
    while (v && above < n * .005f) above += c[--v];
    peak = max(peak, v / 255.f);
    while (v && above < n * .05f) above += c[--v];
    most = max(most, v / 255.f);
  }
  const float top = max(most, min(.9f * peak, 2 * most));      // bright paper must not burn out, even if it is small
  if (top > .55f && top < .85f) return;
  float next = exposure * (top > .97f ? .4f : .73f / max(top, .03f));
  next = min(max(next, 1.f), 1200.f);
  if (next > 12) next = min(max(roundf(next / 16.26f), 1.f), 73.f) * 16.26f;       // whole flickers of lamps on 60 Hz
  if ((int)lrintf(next) != exposure) applySetting("exposure", (int)lrintf(next));
}

// Mean colour from every 11th pair of rows: odd, because lamp stripes repeat every 4 pairs
static void quickMean(const uint8_t *f, float mean[3]) {
  uint32_t r = 0, g = 0, b = 0, n = 0;
  for (int y = 0; y < H; y += 22) {
    const uint8_t *p = f + (size_t)y * W, *q = p + W;
    for (int x = 0; x < W; x += 2) { b += p[x]; g += p[x + 1] + q[x]; r += q[x + 1]; }
    n += W / 2;
  }
  mean[0] = r / (255.f * n); mean[1] = g / (510.f * n); mean[2] = b / (255.f * n);
}

static void look(const String &line) {
  uint32_t t0 = millis();
  const bool sent = line.startsWith("LOOK sent"), show = line.startsWith("LOOK show"), live = line.startsWith("LIVE"), again = live || line.startsWith("WATCH");
  int x = 288, y = 176, w = 224, h = 224;
  const char *numbers = line.c_str() + (sent || show ? 9 : again && !live ? 5 : 4);
  while (*numbers == ' ') numbers++;
  if (*numbers && (sscanf(numbers, "%d %d %d %d", &x, &y, &w, &h) != 4 || x < 0 || y < 0 || w < 48 || h < 48 || x + w > W / 2 || y + h > H / 2)) {
    Serial.println("#ERR area must lie inside 800 x 576 and be at least 48 x 48");
    return;
  }
  if (!grabFresh()) return;
  if (sent && !receive()) { Serial.println("#ERR frame incomplete"); return; }
  // patches of 48 pixels, 16 apart, that lie inside
  const int32_t c0 = (x + 15) / 16, r0 = (y + 15) / 16, c1 = (x + w - 48) / 16 + 1, r1 = (y + h - 48) / 16 + 1;
  const int32_t area[4] = {r0, c0, max(r1 - r0, (int32_t)1), max(c1 - c0, (int32_t)1)};
  // When watching, the next frame is taken while this one is being worked out. A single LOOK gains nothing: it would
  // find a frame begun before the question and have to wait for another
  depth_photo_done = again ? release : nullptr;
  if (live && !senderReady()) { Serial.println("#ERR no memory"); release(); return; }
  for (int n = 0;; n++) {
    const uint32_t t1 = millis();
    const int64_t begun = (int64_t)held->timestamp.tv_sec * 1000000 + held->timestamp.tv_usec;
    uint8_t *small = show ? preview() : nullptr;
    uint8_t *const packet = packets[n & 1];
    if (again && automatic) keepExposed(x, y, w, h);
    if (live) greenPicture(packet + DEPTH_PATCHES * 2);
    if (!workRoom()) return;
    float mean[3];
    if (again) quickMean(held->buf, mean);
    else depth_raw_mean(held->buf, mean);
    depth_reading a;
    const int failed = depth_look(depth_raw_rows, held->buf, 1, mean, area,
                                  DEPTH_HALF | (live || sent ? DEPTH_MAP : 0) | (n % 20 ? DEPTH_SAME_LAMPS : 0), work, ROOM, &result, &a);
    workDone();
    if (!again) release();
    if (live) xSemaphoreTake(sent_all, portMAX_DELAY);
    if (failed) { if (live) xSemaphoreGive(sent_all); Serial.println("#ERR no memory for depth"); return; }
    const uint32_t t2 = millis();
    snprintf(packetLine, sizeof packetLine, "#%s %d %.2f %.2f %.1f %.1f %.2f %d %d %d %d %u %u parts=%u,%u,%u exposure=%d\n", live ? "LIVE" : again ? "WATCH" : "LOOK", (int)a.found, a.cm, a.plus_minus, a.tilt_x, a.tilt_y, a.share,
                  (int)a.area[1] * 16, (int)a.area[0] * 16, (int)a.area[3] * 16 + 32, (int)a.area[2] * 16 + 32,
                  again ? (unsigned)((esp_timer_get_time() - begun) / 1000) : (unsigned)(t1 - t0), (unsigned)(t2 - t1),
                  (unsigned)a.ms[0], (unsigned)a.ms[1], (unsigned)a.ms[2], exposure);
    if (!live) Serial.print(packetLine);
    if (small) sendBand(0, small, SMALL);
    if (sent) sendBand(0, (uint8_t *)&result, sizeof result);
    if (live) {
      uint16_t *map = (uint16_t *)packet;
      for (int k = 0; k < DEPTH_PATCHES; k++) {
        const int r = k / DEPTH_COLS - a.area[0], c = k % DEPTH_COLS - a.area[1];
        const bool in = r >= 0 && c >= 0 && r < a.area[2] && c < a.area[3];
        map[k] = in && result.valid[k] ? (uint16_t)lrintf(result.cm[k] * 100) : 0;
      }
      sending = packet;
      sendingSize = PACKET;
      xTaskNotifyGive(sender);
    }
    if (!again) return;
    if (Serial.available() || !grab()) {
      if (live) { xSemaphoreTake(sent_all, portMAX_DELAY); xSemaphoreGive(sent_all); }
      return;
    }
  }
}

static void depth(bool raw, bool sent) {
  if (!grabFresh()) return;
  if (sent && !receive()) { Serial.println("#ERR frame incomplete"); return; }
  uint8_t *small = preview();
  if (!small || !workRoom()) return;
  float mean[3];
  depth_raw_mean(held->buf, mean);
  int failed = depth_run(depth_raw_rows, held->buf, 1, mean, 4, work, ROOM, &result);
  workDone();
  if (failed) { Serial.println("#ERR no memory for depth"); return; }
  Serial.printf("#DEPTH %u %d %d stack=%u ram=%u psram=%u\n", (unsigned)sizeof result, SMALL, raw ? (int)FRAME : 0,
                (unsigned)uxTaskGetStackHighWaterMark(nullptr), (unsigned)ESP.getMinFreeHeap(), (unsigned)ESP.getMinFreePsram());
  if (sendBand(0, (uint8_t *)&result, sizeof result) && sendBand(1, small, SMALL) && raw) sendBand(2, held->buf, FRAME);
  release();
}


static void stat() {
  if (!grabFresh()) return;
  static uint32_t hist[4][256];
  memset(hist, 0, sizeof hist);
  for (int y = 0; y < H; y++) {
    const uint8_t *p = held->buf + (size_t)y * W;
    for (int x = 0; x < W; x++) hist[(y & 1) * 2 + (x & 1)][p[x]]++;
  }
  Serial.print("#STAT");
  for (auto &h : hist) {
    float mean = 0; uint32_t cum = 0; int p95 = -1;
    for (int k = 0; k < 256; k++) {
      mean += (float)k * h[k];
      cum += h[k];
      if (p95 < 0 && cum >= FRAME / 4 * 0.95f) p95 = k;
    }
    Serial.printf(" %.4f %.4f %.4f", p95 / 255.f, mean / (FRAME / 4) / 255, (float)h[255] / (FRAME / 4));
  }
  Serial.println();
}

// Watches the camera's sync wires directly: what is the sensor really sending?
static void probe() {
  const int VS = 25, HR = 23, PC = 22;
  pcnt_config_t c = {};
  c.pulse_gpio_num = PC; c.ctrl_gpio_num = HR;
  c.unit = PCNT_UNIT_0; c.channel = PCNT_CHANNEL_0;
  c.pos_mode = PCNT_COUNT_INC; c.neg_mode = PCNT_COUNT_DIS;
  c.lctrl_mode = PCNT_MODE_DISABLE; c.hctrl_mode = PCNT_MODE_KEEP;
  c.counter_h_lim = 32767; c.counter_l_lim = 0;
  pcnt_unit_config(&c);
  pcnt_filter_disable(PCNT_UNIT_0);
  pcnt_counter_resume(PCNT_UNIT_0);
  auto waitLevel = [](int pin, int level, uint32_t ms) {
    for (uint32_t t = millis(); gpio_get_level((gpio_num_t)pin) != level;)
      if (millis() - t > ms) return false;
    return true;
  };
  bool ok = waitLevel(VS, 0, 5000) && waitLevel(VS, 1, 5000);
  uint32_t t0 = micros(), lines = 0;
  int16_t n = 0, lo = 32767, hi = 0;
  waitLevel(VS, 0, 5000);
  int prev = 0;
  uint32_t t = millis();
  while (ok && !gpio_get_level((gpio_num_t)VS) && millis() - t < 6000) {
    int h = gpio_get_level((gpio_num_t)HR);
    if (h && !prev) pcnt_counter_clear(PCNT_UNIT_0);
    if (!h && prev) {
      pcnt_get_counter_value(PCNT_UNIT_0, &n);
      lines++;
      lo = min(lo, n); hi = max(hi, n);
    }
    prev = h;
  }
  Serial.printf("#PROBE sync=%d frame_ms=%.1f lines=%u bytes_per_line=%d..%d\n", ok,
                (micros() - t0) / 1000.0, (unsigned)lines, lo, hi);
}

static void info() {
  sensor_t *s = esp_camera_sensor_get();
  if (!s) { Serial.println("#ERR no sensor"); return; }
  camera_sensor_info_t *i = esp_camera_sensor_get_info(&s->id);
  Serial.printf("#INFO sensor=%s pid=0x%04x psram=%u free=%u chip=%s rev=%d\n", i ? i->name : "unknown",
                s->id.PID, (unsigned)ESP.getPsramSize(), (unsigned)ESP.getFreePsram(),
                ESP.getChipModel(), ESP.getChipRevision());
}

void setup() {
  pinMode(4, OUTPUT); digitalWrite(4, LOW);   // flash LED off
  Serial.setTxBufferSize(4096);
  Serial.setRxBufferSize(8192);
  Serial.begin(2000000);
  Serial.setTimeout(200);
  if (startCamera()) { lockEverything(); Serial.println("#READY"); }
}

void loop() {
  if (!Serial.available()) { delay(2); return; }
  String line = Serial.readStringUntil('\n');
  line.trim();
  if (line == "INFO") info();
  else if (line == "STAT") stat();
  else if (line == "LOAD") {
    kept = false;
    if (grab()) { kept = receive(); Serial.println(kept ? "#LOAD ok" : "#ERR frame incomplete"); }
  } else if (line == "UNLOAD") { kept = false; release(); Serial.println("#UNLOAD"); }
  else if (line == "VIEW") view();
  else if (line.startsWith("LOOK") || line.startsWith("WATCH") || line.startsWith("LIVE")) look(line);
  else if (line.startsWith("DEPTH")) depth(line.endsWith("raw"), line.endsWith("sent"));
  else if (line == "PROBE") probe();
  else if (line.startsWith("CAP")) capture(constrain((int)line.substring(4).toInt(), 1, 64));
  else if (line == "REG") {
    sensor_t *s = esp_camera_sensor_get();
    Serial.print("#REG");
    for (int r = 0; r < 512 && s; r++) Serial.printf(" %02x", s->get_reg(s, r, 0xff));
    Serial.println();
  } else if (line.startsWith("WREG ")) {
    unsigned a = 0, v = 0;
    sensor_t *s = esp_camera_sensor_get();
    if (s && sscanf(line.c_str() + 5, "%x %x", &a, &v) == 2) s->set_reg(s, a, 0xff, v);
    Serial.printf("#WREG %x %x\n", a, v);
  } else if (line.startsWith("SET ")) {
    int sp = line.lastIndexOf(' ');
    String name = line.substring(4, sp);
    int v = line.substring(sp + 1).toInt();
    Serial.printf("#SET %s %d -> %d\n", name.c_str(), v, applySetting(name, v));
  } else Serial.println("#ERR unknown command");
}
