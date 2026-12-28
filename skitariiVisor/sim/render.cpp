// Host-side renderer for the Skitarii visor sketch.
//
// Compiles the ACTUAL firmware (skitariiVisor.ino) against stub Arduino and
// NeoPixel headers, drives a fake millis(), and paints each frame to stdout as
// raw RGB24 (or a single PPM in --still mode). Nothing here re-implements the
// animation maths: the sketch's own channel table and frame functions decide
// what lights up, and putLed()'s routing decides which controller owns a pixel.
//
// Layout is schematic, not a photogrammetric trace of the visor: one large ring
// upper-left, the three small rings in a triangle upper-right, breathing strip
// as a bar along the bottom. Only channels in the sketch's table are drawn, so
// the same renderer works with the D4 ring chain disabled or restored.

#include <Arduino.h>
#include <Adafruit_NeoPixel.h>

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

uint32_t   g_host_millis = 0;
HostSerial Serial;

// ---- the firmware under test, unmodified -----------------------------------
#include "skitariiVisor.ino"

// ------------------------------------------------------------------ geometry
static const int    CW = 900, CH = 620;
static const double kPi = 3.14159265358979323846;

struct Geo {
  const char *name;
  double cx, cy, rad;      // ring centre and LED-circle radius
  int    core, glow;       // LED dot radius, glow radius (px)
  bool   bar;              // true = straight run, not a ring
  double x0, x1, y;        // bar extents
  int    lx, ly;           // label position in the annotated still
};

static const Geo kGeo[] = {
  { "large",  258.0, 238.0, 152.0, 14, 56, false,   0.0,   0.0,   0.0, 108, 424 },
  { "middle", 600.0, 230.0,  58.0, 10, 36, false,   0.0,   0.0,   0.0, 540, 325 },
  { "top",    740.0, 130.0,  58.0, 10, 36, false,   0.0,   0.0,   0.0, 712, 18 },
  { "bottom", 740.0, 330.0,  58.0, 10, 36, false,   0.0,   0.0,   0.0, 706, 422 },
  { "breath",   0.0,   0.0,   0.0,  7, 24, true,   60.0, 840.0, 524.0, 60, 556 },
};

static const Geo *geoFor(const Channel &ch) {
  const std::string n(ch.name);
  for (const Geo &g : kGeo) if (n == g.name) return &g;
  return nullptr;
}

// Read a pixel through the same routing putLed() wrote it with. With the ring
// chain disabled the strip is the sole controller and indices start at 0.
static uint32_t colorAt(const Channel &ch, uint16_t i) {
  const uint32_t idx = (uint32_t)ch.start + i;
  const Adafruit_NeoPixel *ringCtl = Adafruit_NeoPixel::onPin(PIN_RINGS);
  const bool onStrip = !ringCtl || (!BREATH_ON_RING_CHAIN && idx >= RING_TOTAL);
  const Adafruit_NeoPixel *ctl = onStrip ? Adafruit_NeoPixel::onPin(PIN_BREATH) : ringCtl;
  const uint32_t j = (onStrip && ringCtl) ? idx - RING_TOTAL : idx;
  return (ctl && j < ctl->numPixels()) ? ctl->shown()[j] : 0u;
}

static void layout(const Channel &ch, std::vector<double> &xs,
                   std::vector<double> &ys, int &core, int &glow) {
  xs.assign(ch.count, 0.0);
  ys.assign(ch.count, 0.0);
  core = 10;
  glow = 36;
  const Geo *g = geoFor(ch);
  if (!g) return;
  core = g->core;
  glow = g->glow;
  if (g->bar) {
    const double n = (double)ch.count;
    for (uint16_t i = 0; i < ch.count; i++) {
      xs[i] = g->x0 + (g->x1 - g->x0) * ((double)i + 0.5) / n;
      ys[i] = g->y;
    }
  } else {
    for (uint16_t i = 0; i < ch.count; i++) {
      const double a = -kPi / 2.0 + 2.0 * kPi * (double)i / (double)ch.count;
      xs[i] = g->cx + g->rad * cos(a);
      ys[i] = g->cy + g->rad * sin(a);
    }
  }
}

// ------------------------------------------------------------------ painting
static void splat(std::vector<float> &fb, int px, int py, float r, float g,
                  float b, float w) {
  if (px < 0 || py < 0 || px >= CW || py >= CH || w <= 0.0f) return;
  const size_t o = ((size_t)py * CW + px) * 3;
  fb[o]     += r * w;
  fb[o + 1] += g * w;
  fb[o + 2] += b * w;
}

static void addDot(std::vector<float> &fb, double x, double y, int rr, int gr,
                   float r, float g, float b) {
  const float coreW = 1.8f, glowW = 0.55f;
  const int x0 = (int)floor(x), y0 = (int)floor(y);
  for (int dy = -gr; dy <= gr; dy++) {
    for (int dx = -gr; dx <= gr; dx++) {
      const double d = sqrt((double)dx * dx + (double)dy * dy);
      float w = 0.0f;
      if (d <= (double)rr) {
        w = coreW;
      } else if (d < (double)gr) {
        const float t = 1.0f - (float)((d - (double)rr) / (double)(gr - rr));
        w = glowW * t * t;
      }
      splat(fb, x0 + dx, y0 + dy, r, g, b, w);
    }
  }
}

static void addRingOutline(std::vector<float> &fb, double cx, double cy,
                           double rad, int w, float v) {
  const int R = (int)ceil(rad) + w + 1;
  for (int dy = -R; dy <= R; dy++) {
    for (int dx = -R; dx <= R; dx++) {
      const double d = sqrt((double)dx * dx + (double)dy * dy);
      if (fabs(d - rad) <= (double)w) {
        splat(fb, (int)round(cx) + dx, (int)round(cy) + dy, v, v, v * 1.25f, 1.0f);
      }
    }
  }
}

static void addBarOutline(std::vector<float> &fb, double x0, double x1, double y,
                          int half, float v) {
  for (int px = (int)x0 - 14; px <= (int)x1 + 14; px++) {
    for (int py = (int)y - half; py <= (int)y + half; py++) {
      const bool edge = (py == (int)y - half) || (py == (int)y + half) ||
                        (px == (int)x0 - 14) || (px == (int)x1 + 14);
      if (edge) splat(fb, px, py, v, v, v * 1.25f, 1.0f);
    }
  }
}

static std::vector<float> buildFrame() {
  std::vector<float> fb((size_t)CW * CH * 3, 0.0f);

  // Background: a dim workshop grey, not pure black.
  for (size_t i = 0; i < fb.size(); i += 3) {
    fb[i] = 11.0f; fb[i + 1] = 12.0f; fb[i + 2] = 16.0f;
  }

  // Aperture rims, so the geometry reads as the visor it lives in.
  for (uint8_t c = 0; c < CHANNEL_COUNT; c++) {
    const Geo *gp = geoFor(kChannels[c]);
    if (!gp) continue;
    const Geo &g = *gp;
    if (g.bar) addBarOutline(fb, g.x0, g.x1, g.y, 16, 30.0f);
    else       addRingOutline(fb, g.cx, g.cy, g.rad + g.core + 9.0, 2, 30.0f);
  }

  std::vector<double> xs, ys;
  int core, glow;
  for (uint8_t c = 0; c < CHANNEL_COUNT; c++) {
    const Channel &ch = kChannels[c];
    layout(ch, xs, ys, core, glow);
    for (uint16_t i = 0; i < ch.count; i++) {
      const uint32_t col = colorAt(ch, i);
      const float r = (float)((col >> 16) & 0xFF) / 255.0f * 255.0f;
      const float g = (float)((col >> 8) & 0xFF) / 255.0f * 255.0f;
      const float b = (float)(col & 0xFF) / 255.0f * 255.0f;
      if (r <= 0.5f && g <= 0.5f && b <= 0.5f) continue;   // dark LED: no light
      addDot(fb, xs[i], ys[i], core, glow, r, g, b);
    }
  }
  return fb;
}

static void writeRaw(const std::vector<float> &fb, FILE *out) {
  static std::vector<unsigned char> rgb;
  rgb.resize((size_t)CW * CH * 3);
  for (size_t i = 0; i < rgb.size(); i += 3) {
    for (int c = 0; c < 3; c++) {
      // Filmic rolloff so additive glow saturates instead of clipping flat.
      const float v = fb[i + c];
      const float t = 255.0f * (1.0f - expf(-v / 170.0f));
      int iv = (int)(t + 0.5f);
      if (iv > 255) iv = 255;
      if (iv < 0) iv = 0;
      rgb[i + c] = (unsigned char)iv;
    }
  }
  fwrite(rgb.data(), 1, rgb.size(), out);
}

static void writePPM(const std::vector<float> &fb, FILE *out) {
  std::vector<unsigned char> rgb;
  rgb.resize((size_t)CW * CH * 3);
  for (size_t i = 0; i < rgb.size(); i += 3) {
    for (int c = 0; c < 3; c++) {
      const float v = fb[i + c];
      const float t = 255.0f * (1.0f - expf(-v / 170.0f));
      int iv = (int)(t + 0.5f);
      if (iv > 255) iv = 255;
      if (iv < 0) iv = 0;
      rgb[i + c] = (unsigned char)iv;
    }
  }
  fprintf(out, "P6\n%d %d\n255\n", CW, CH);
  fwrite(rgb.data(), 1, rgb.size(), out);
}

// ----------------------------------------------------------------------- main
int main(int argc, char **argv) {
  setup();

  if (argc > 2 && strcmp(argv[1], "--still") == 0) {
    g_host_millis = (uint32_t)strtoul(argv[2], nullptr, 10);
    loop();
    writePPM(buildFrame(), stdout);
    return 0;
  }

  // One "NAME x y palette count" line per drawn channel, for the still's labels.
  if (argc > 1 && strcmp(argv[1], "--labels") == 0) {
    for (uint8_t c = 0; c < CHANNEL_COUNT; c++) {
      const Channel &ch = kChannels[c];
      if (const Geo *g = geoFor(ch))
        printf("%s %d %d %s %u\n", ch.name, g->lx, g->ly, kPalettes[ch.palette].name, (unsigned)ch.count);
    }
    return 0;
  }

  const int fps = 25;
  const int frames = fps * 10;          // 10 s covers ~3.6 breath cycles
  for (int f = 0; f < frames; f++) {
    g_host_millis += (uint32_t)(1000 / fps);
    loop();
    writeRaw(buildFrame(), stdout);
  }
  return 0;
}
