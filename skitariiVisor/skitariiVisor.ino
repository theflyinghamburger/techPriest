/*
 * Skitarii visor — NeoPixel ring driver + breathing channel
 *
 * Target : ESP32 (any variant), Arduino core, Adafruit NeoPixel library
 * Look   : every ring is a spinning wheel — a comb of lit groups rotating one
 *          LED per step, drawn in hard levels (an LED inside the comb sits at
 *          full brightness, one outside it is dark, nothing between). Large,
 *          middle, top and bottom all turn, but top and bottom run backwards
 *          against the large ring and the middle ring runs red. The strip
 *          breathes over a floor so it never goes fully dark.
 *
 * CHAIN ORDER — data leaves the controller and hits the LARGE ring first:
 *
 *   PIN_RINGS --DIN--> [0] LARGE --DIN--> [1] SMALL top --DIN-->
 *                      [2] SMALL middle --DIN--> [3] SMALL bottom
 *
 *   PIN_BREATH --DIN--> [4] breathing strip (fades up and down)
 *
 * Set BREATH_ON_RING_CHAIN = true to daisy-chain the breathing strip behind
 * the bottom ring instead of giving it its own GPIO. PIN_BREATH is then unused.
 *
 * EXTENDING: a channel is one row in kChannels plus one frame function.
 * Add a row, add a style to RingStyle, handle it in renderChannel(). The
 * animation code never touches pins or buffer maths — it writes through
 * putLed(), which routes to whichever controller owns that pixel index.
 * Spin direction and hue are table fields, not code: flip `dir` or `palette`
 * on a row and the animation follows.
 */

#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <PubSubClient.h>
#include <math.h>
#include <string.h>

// =====================================================================
//  CONFIGURATION — the only block you should need to edit
// =====================================================================

// --- Ring geometry --------------------------------------------------
// D4 ring chain is currently DISABLED (commented out below) — only the D5
// strip runs. Search for "D4" to find every block and restore the rings.
constexpr uint16_t LARGE_LEDS  = 16;   // pixels on the large ring
constexpr uint16_t SMALL_LEDS  = 8;    // pixels on EACH small ring
constexpr uint16_t BREATH_LEDS = 40;   // pixels on the breathing strip (D5 — now the only output)

// --- Pins -----------------------------------------------------------
constexpr uint8_t PIN_RINGS  = 4;      // GPIO -> DIN of the LARGE ring (first in chain)
constexpr uint8_t PIN_BREATH = 5;      // GPIO -> DIN of the breathing strip

// Daisy-chain the breathing strip behind the bottom ring (no second GPIO).
constexpr bool BREATH_ON_RING_CHAIN = false;

// --- Look -----------------------------------------------------------
constexpr uint8_t  MAX_BRIGHTNESS = 140;   // 0-255 cap; keeps current and heat sane
constexpr uint16_t FRAME_MS       = 20;    // 50 fps is plenty for NeoPixel
constexpr float    GAMMA          = 2.8f;  // display gamma; 1.0 = linear, 2.2 = sRGB-ish

// Linear floor for the breathing strip: it fades between BREATH_FLOOR and 1.0,
// never to black. Gamma lifts this, so the visible resting glow is brighter
// than the number suggests — lower it for a dimmer resting state.
constexpr float    BREATH_FLOOR   = 0.02f;

// Palette intensities, 0-255. Animations scale these; they are not raw output.
constexpr uint8_t BLUE_BASE = 10;    // resting glow — nothing ever goes fully dark
constexpr uint8_t BLUE_MID  = 90;    // body of a sweep
constexpr uint8_t BLUE_HOT  = 235;   // comet head / peak of the breath

constexpr uint8_t RED_BASE = 10;
constexpr uint8_t RED_MID  = 90;
constexpr uint8_t RED_HOT  = 235;

constexpr uint8_t GREEN_BASE  = 10;
constexpr uint8_t GREEN_MID   = 90;
constexpr uint8_t GREEN_HOT   = 235;

constexpr uint8_t LBLUE_BASE  = 10;
constexpr uint8_t LBLUE_MID   = 90;
constexpr uint8_t LBLUE_HOT   = 235;

constexpr uint8_t PURPLE_BASE = 10;
constexpr uint8_t PURPLE_MID  = 90;
constexpr uint8_t PURPLE_HOT  = 235;

// Comet section length: how many LEDs either side of a head stay lit. The lit
// block is 2*reach+1 LEDs wide. 0 = a single hot LED.
constexpr uint8_t LARGE_COMET_REACH = 3;   // large ring: 7 LEDs lit per head
constexpr uint8_t SMALL_COMET_REACH = 2;   // small rings: 5 LEDs lit per head

// Spinning-wheel geometry, per ring: `spokes` lit groups equally spaced around
// the ring, each `width` LEDs wide. Between two groups sit
// (count/spokes - width) dark LEDs. `spokes` must divide the ring count or the
// comb tears where it wraps, and `width` must stay below the slot length or
// adjacent groups merge and the ring reads as solid. setup() warns on both.
constexpr uint8_t  LARGE_WHEEL_SPOKES = 2;   // large ring: 2 groups of 3 = 6 lit of 16
constexpr uint8_t  LARGE_WHEEL_WIDTH  = 3;
constexpr uint8_t  SMALL_WHEEL_SPOKES = 2;   // small rings: 2 groups of 2 = 4 lit of 8
constexpr uint8_t  SMALL_WHEEL_WIDTH  = 2;
constexpr uint32_t WHEEL_STEP_MS      = 100; // ms per LED step. The source used 50 — see frameWheel.

// --- Timing (milliseconds) ------------------------------------------
constexpr uint32_t COMET_PERIOD_MS  = 3600;  // one full lap of a comet ring
constexpr uint32_t CHASE_STEP_MS    = 700;   // one chase step
constexpr uint32_t BREATH_PERIOD_MS = 2800;  // one fade up and back down (was 4200)
constexpr uint32_t GLOW_PERIOD_MS   = 5200;  // slow swell under everything
constexpr uint32_t LENS_SCAN_MS     = 1600;  // one orbit of the targeting-lens beam
constexpr uint32_t LENS_LOCK_MS     = 2400;  // lock-on flash of the whole lens

// --- Network (hardcoded — props join the hotspot, broker rides the Pi) --
constexpr const char *WIFI_SSID   = "Noosphere_512";
constexpr const char *WIFI_PASS   = "Mechanicus@Nov";
constexpr const char *MQTT_HOST   = "192.168.50.1";  // Pi uap0 — the hotspot gateway
constexpr uint16_t    MQTT_PORT   = 1883;
constexpr const char *MQTT_CLIENT = "skitarii-visor";
constexpr const char *TOPIC_PROPS = "props";         // broadcast: kiosk A/B/C/D
constexpr const char *TOPIC_VISOR = "prop/visor";    // visor-specific messages
constexpr uint32_t WIFI_RETRY_MS  = 5000;  // ms between WiFi join attempts
constexpr uint32_t MQTT_RETRY_MS  = 5000;  // ms between broker connect attempts

// =====================================================================
//  PALETTES
// =====================================================================

struct Palette {
  const char *name;
  uint8_t base, mid, hot;   // intensity levels the animations scale
  uint8_t r, g, b;          // hue those intensities are written to
};

enum PaletteId : uint8_t {
  PAL_BLUE = 0, PAL_RED = 1, PAL_GREEN = 2, PAL_LBLUE = 3, PAL_PURPLE = 4, PAL_COUNT = 5
};

constexpr Palette kPalettes[PAL_COUNT] = {
  { "blue",   BLUE_BASE,   BLUE_MID,   BLUE_HOT,   0,   0,   255 },
  { "red",    RED_BASE,    RED_MID,    RED_HOT,    255, 0,   0   },
  { "green",  GREEN_BASE,  GREEN_MID,  GREEN_HOT,  0,   255, 0   },
  { "lblue",  LBLUE_BASE,  LBLUE_MID,  LBLUE_HOT,  100, 180, 255 },
  { "purple", PURPLE_BASE, PURPLE_MID, PURPLE_HOT, 150, 0,   255 },
};

// =====================================================================
//  CHANNEL TABLE
// =====================================================================

enum RingStyle : uint8_t { STYLE_COMET, STYLE_CHASE, STYLE_LENS, STYLE_BREATH, STYLE_WHEEL };

struct Channel {
  const char *name;     // for the boot print
  uint16_t    start;    // first pixel index in the buffer
  uint16_t    count;    // pixels in this channel
  RingStyle   style;
  uint8_t     phase;    // chase-step / lens-scan offset; unused by comet
  int8_t      dir;      // +1 forward spin, -1 reverse spin (STYLE_COMET only)
  uint8_t     palette;  // index into kPalettes
  uint8_t     reach;    // LEDs lit either side of a comet head (STYLE_COMET only)
  uint8_t     heads;    // 1 = one sweeping head, 2 = opposed pair (STYLE_COMET only)
  uint8_t     spokes;   // lit groups per revolution (STYLE_WHEEL only)
  uint8_t     width;    // LEDs lit inside each group (STYLE_WHEEL only)
};

constexpr uint16_t RING_TOTAL  = LARGE_LEDS + 3 * SMALL_LEDS;
constexpr uint16_t BUFFER_SIZE = RING_TOTAL + (BREATH_ON_RING_CHAIN ? BREATH_LEDS : 0);

// All four rings are spinning wheels. Top and bottom turn against the large
// ring; the middle ring turns with it, in red. `reach` and `heads` are ignored
// by the wheel and kept populated so a row can flip back to STYLE_COMET.
// D4 ring channels DISABLED — uncomment to restore, and set the breath row's
// start back to RING_TOTAL when the ring chain returns.
Channel kChannels[] = {
  // { "large",  0,                           LARGE_LEDS,  STYLE_WHEEL,  0, +1, PAL_BLUE, LARGE_COMET_REACH, 1, LARGE_WHEEL_SPOKES, LARGE_WHEEL_WIDTH },
  // { "top",    LARGE_LEDS,                  SMALL_LEDS,  STYLE_WHEEL,  0, -1, PAL_BLUE, SMALL_COMET_REACH, 1, SMALL_WHEEL_SPOKES, SMALL_WHEEL_WIDTH },
  // { "middle", LARGE_LEDS + SMALL_LEDS,     SMALL_LEDS,  STYLE_WHEEL,  0, +1, PAL_RED,  SMALL_COMET_REACH, 1, SMALL_WHEEL_SPOKES, SMALL_WHEEL_WIDTH },
  // { "bottom", LARGE_LEDS + 2 * SMALL_LEDS, SMALL_LEDS,  STYLE_WHEEL,  0, -1, PAL_BLUE, SMALL_COMET_REACH, 1, SMALL_WHEEL_SPOKES, SMALL_WHEEL_WIDTH },
  { "breath", 0,                             BREATH_LEDS, STYLE_BREATH, 0, +1, PAL_BLUE, 0,                  1, 0, 0 },  // start 0: sole controller (was RING_TOTAL while D4 active)
};

constexpr uint8_t CHANNEL_COUNT = sizeof(kChannels) / sizeof(kChannels[0]);

// =====================================================================
//  CONTROLLERS
// =====================================================================

// Adafruit_NeoPixel rings(BUFFER_SIZE, PIN_RINGS, NEO_GRB + NEO_KHZ800);  // D4 ring chain DISABLED
Adafruit_NeoPixel breath(BREATH_LEDS, PIN_BREATH, NEO_GRB + NEO_KHZ800);

// Precomputed gamma table so fades read as smooth to the eye.
uint8_t gtable[256];

inline uint8_t gamma(uint8_t v) { return gtable[v]; }

// Route one pixel to whichever controller owns its index.
inline void putLed(uint16_t idx, uint8_t r, uint8_t g, uint8_t b) {
  // D4 ring routing DISABLED — restore together with the rings controller:
  // if (BREATH_ON_RING_CHAIN) {
  //   if (idx < rings.numPixels()) rings.setPixelColor(idx, r, g, b);
  //   return;
  // }
  // if (idx < RING_TOTAL) rings.setPixelColor(idx, r, g, b);
  // else if (idx - RING_TOTAL < breath.numPixels()) breath.setPixelColor(idx - RING_TOTAL, r, g, b);
  if (idx < breath.numPixels()) breath.setPixelColor(idx, r, g, b);
}

// Write one animation intensity (0..1) through gamma into a palette's hue.
inline void putHue(uint16_t idx, const Palette &pal, float v) {
  v = fminf(fmaxf(v, 0.0f), 1.0f);
  const uint8_t lvl = gamma((uint8_t)(v * 255.0f));
  putLed(idx,
         (uint8_t)((uint32_t)pal.r * lvl / 255u),
         (uint8_t)((uint32_t)pal.g * lvl / 255u),
         (uint8_t)((uint32_t)pal.b * lvl / 255u));
}

inline void flushLeds() {
  // rings.show();  // D4 ring chain DISABLED
  if (!BREATH_ON_RING_CHAIN) breath.show();
}

// =====================================================================
//  ANIMATIONS
// =====================================================================

constexpr float kTau = 6.28318531f;

// Shortest way round a ring between two positions.
inline float ringDist(float a, float b, float n) {
  float d = fabsf(a - b);
  return fminf(d, n - d);
}

// Integer form, for styles that work in whole LEDs. Written out longhand
// because Arduino's abs() is a macro that misbehaves on some int arguments.
inline int ringDistInt(int a, int b, int n) {
  int d = a - b;
  if (d < 0) d = -d;
  return (d > n - d) ? n - d : d;
}

// Comet ring: a hard-edged block of `reach` LEDs on either side of each head,
// sweeping at COMET_PERIOD_MS. There are no intermediate levels — an LED inside
// the block sits at full brightness, one outside it is dark. `dir` picks the
// spin direction, `palette` the hue.
void frameComet(const Channel &ch, uint32_t t) {
  const int     n     = (int)ch.count;
  const int     reach = (int)ch.reach;
  const Palette &pal  = kPalettes[ch.palette];

  const float lap  = fmodf((float)t / (float)COMET_PERIOD_MS, 1.0f);
  const float spin = (ch.dir < 0) ? -1.0f : 1.0f;
  // Snap to the nearest LED so the block stays a stable 2*reach+1 wide as it
  // sweeps, instead of a threshold that flickers between lengths mid-step.
  const int head  = (int)floorf(fmodf(lap * n * spin + n, n) + 0.5f) % n;
  const int head2 = (head + n / 2) % n;
  const bool pair = (ch.heads >= 2);

  for (int i = 0; i < n; i++) {
    const bool lit = (ringDistInt(i, head, n) <= reach) ||
                     (pair && ringDistInt(i, head2, n) <= reach);
    putHue((uint16_t)(ch.start + i), pal, lit ? 1.0f : 0.0f);
  }
}

// Spinning wheel: `spokes` groups of `width` lit LEDs, rotating one LED per
// WHEEL_STEP_MS, in hard levels. Ported from the techPriest LEDGoggles
// `spinningWheelsLED()`, whose comb is ((offset + z) & 7) < 2 — two lit LEDs of
// every eight, stepping every `wait` ms and wrapping the offset at 8.
//
// That source drives a LINEAR strip and writes every LED twice, at z and at
// N-1-z, so the picture is mirrored about the strip centre. A ring has no
// centre, and the mirror does not survive the change of geometry: measured on
// an 8-LED ring, three of the eight steps come out fully dark, because the
// mirror halves the ring to four positions while the comb period stays eight.
// On the 16-LED ring it survives but reads as a mirrored pair rather than a
// wheel. So the mirror is dropped and the comb is made to tile the closed loop
// instead — same integer stepping, same tempo, no seam.
//
// Group geometry is per channel rather than derived from ring size, so any ring
// can carry any number of groups at any width. The slot length is count/spokes
// and `width` must stay below it, or adjacent groups merge and the ring reads
// as solid; setup() warns if either invariant breaks.
//
// Tempo: the source steps every 50 ms, which against its period-8 comb repeats
// the pattern every 400 ms. WHEEL_STEP_MS is 100 here, which holds the small
// rings' 4-LED slot at that same 400 ms; at 50 it would run at 5 Hz, twice the
// source's rate and likely to strobe on real hardware.
void frameWheel(const Channel &ch, uint32_t t) {
  const int      n      = (int)ch.count;
  const int      spokes = (int)ch.spokes;
  const Palette &pal    = kPalettes[ch.palette];

  if (spokes < 1 || n < spokes) return;   // nothing sane to draw

  const int period = n / spokes;          // LEDs per group slot
  const int width  = (int)ch.width;
  const int spin   = (ch.dir < 0) ? -1 : 1;
  const int offset = (int)((t / WHEEL_STEP_MS) % (uint32_t)n) * spin;

  for (int i = 0; i < n; i++) {
    // LED i shows the comb slot sitting `offset` LEDs behind it, so the comb
    // rotates instead of the indices being relabelled.
    int s = (i - offset) % n;
    if (s < 0) s += n;
    putHue((uint16_t)(ch.start + i), pal, ((s % period) < width) ? 1.0f : 0.0f);
  }
}

// Chase: steps flash in phase order, each decaying. `palette` sets the hue.
void frameChase(const Channel &ch, uint32_t t) {
  const float    n   = (float)ch.count;
  const Palette &pal = kPalettes[ch.palette];

  const uint32_t step = (uint32_t)(t / CHASE_STEP_MS);
  const float age = (float)(t % CHASE_STEP_MS) / (float)CHASE_STEP_MS;  // 0..1 in-step
  const bool  lit = (fmodf((float)step, 3.0f) == (float)ch.phase);

  // Squared decay: snappy at the top of the flash, long tail at the bottom.
  const float flash = lit ? (1.0f - age) * (1.0f - age) : 0.0f;

  const float swell = 0.5f - 0.5f * cosf(kTau * fmodf((float)t, (float)GLOW_PERIOD_MS)
                                         / (float)GLOW_PERIOD_MS);
  const float base  = (pal.base / 255.0f) * (0.35f + 0.65f * swell);

  for (uint16_t i = 0; i < ch.count; i++) {
    // A soft gradient across the ring so the flash is not a flat block.
    const float shape = 0.65f + 0.35f * cosf(kTau * (float)i / n);
    const float v = base + ((pal.hot / 255.0f) * 0.85f + (pal.mid / 255.0f) * 0.35f)
                         * flash * shape;
    putHue(ch.start + i, pal, v);
  }
}

// Targeting lens: four reticle dots hold the cardinal points while a scan beam
// orbits, and every LENS_LOCK_MS the whole ring snaps hot — the lock-on blink.
void frameLens(const Channel &ch, uint32_t t) {
  const float    n   = (float)ch.count;
  const Palette &pal = kPalettes[ch.palette];

  const float swell = 0.5f - 0.5f * cosf(kTau * fmodf((float)t, (float)GLOW_PERIOD_MS)
                                         / (float)GLOW_PERIOD_MS);

  // Reticle: every fourth pixel holds a steady crosshair dot.
  const uint16_t stride = (uint16_t)fmaxf(1.0f, n / 4.0f);
  const float reticle = (pal.mid / 255.0f) * (0.55f + 0.45f * swell);

  // Scan beam: phase-offset per channel so two lenses do not orbit together.
  const float scan = fmodf((float)t + (float)ch.phase * ((float)LENS_SCAN_MS / 4.0f),
                           (float)LENS_SCAN_MS) / (float)LENS_SCAN_MS;
  const float beam = scan * n;

  // Lock-on: a sharp snap that decays across the period.
  const float lock = expf(-6.0f * fmodf((float)t, (float)LENS_LOCK_MS)
                                / (float)LENS_LOCK_MS);

  for (uint16_t i = 0; i < ch.count; i++) {
    float v = (pal.base / 255.0f) * (0.40f + 0.60f * swell);
    if ((i % stride) == 0) v += reticle;

    const float d = ringDist((float)i, beam, n);
    v += (pal.hot / 255.0f) * 0.70f * expf(-(d * d) / (2.0f * 0.9f * 0.9f));
    v += (pal.mid / 255.0f) * 0.40f * fmaxf(0.0f, 1.0f - d / (0.35f * n));

    v += (pal.hot / 255.0f) * 0.85f * lock;

    putHue(ch.start + i, pal, v);
  }
}

// Breathing strip: fades up and back down over a floor so it never goes black.
void frameBreath(const Channel &ch, uint32_t t) {
  const Palette &pal = kPalettes[ch.palette];

  const float phase = fmodf((float)t, (float)BREATH_PERIOD_MS) / (float)BREATH_PERIOD_MS;
  const float eased = 0.5f - 0.5f * cosf(kTau * phase);            // 0 -> 1 -> 0
  // Scale into the palette's hot level so the peak matches the other styles.
  const float v = (BREATH_FLOOR + (1.0f - BREATH_FLOOR) * eased) * (pal.hot / 255.0f);

  for (uint16_t i = 0; i < ch.count; i++) putHue(ch.start + i, pal, v);
}

void renderChannel(const Channel &ch, uint32_t t) {
  switch (ch.style) {
    case STYLE_COMET:  frameComet(ch, t);  break;
    case STYLE_CHASE:  frameChase(ch, t);  break;
    case STYLE_LENS:   frameLens(ch, t);   break;
    case STYLE_BREATH: frameBreath(ch, t); break;
    case STYLE_WHEEL:  frameWheel(ch, t);  break;
  }
}

// =====================================================================
//  NETWORK — MQTT control
// =====================================================================
// The visor joins the hotspot and subscribes to two tiers:
//   props      — broadcast commands. The kiosk publishes A/B/C/D here and each
//                letter repaints the whole visor: animations unchanged, only the
//                palettes shift. The middle small ring carries the accent.
//   prop/visor — visor-only messages; hooked here for finer control later.

WiFiClient wifiClient;
PubSubClient mqtt(wifiClient);

// Repaint every channel: the middle small ring takes the accent palette, all
// others (large, top, bottom, breath) take the main palette.
void setScheme(uint8_t mainPal, uint8_t accentPal) {
  for (uint8_t c = 0; c < CHANNEL_COUNT; c++) {
    kChannels[c].palette = (strcmp(kChannels[c].name, "middle") == 0) ? accentPal : mainPal;
  }
}

// Visor modes — the kiosk's four buttons. PROTECTOR is the boot state and runs
// whether or not the broker is reachable; MQTT messages switch between them.
enum VisorMode : uint8_t { MODE_CONQUEROR = 0, MODE_PROTECTOR = 1, MODE_AEGIS = 2, MODE_CLEANSE = 3 };
uint8_t currentMode = MODE_PROTECTOR;

// One switch case per mode — the single place each mode's colours are defined.
void applyMode() {
  switch (currentMode) {
    case MODE_CONQUEROR: setScheme(PAL_RED,    PAL_BLUE);  break;  // all red,    middle blue
    case MODE_PROTECTOR: setScheme(PAL_BLUE,   PAL_RED);   break;  // all blue,   middle red
    case MODE_AEGIS:     setScheme(PAL_GREEN,  PAL_LBLUE); break;  // all green,  middle light blue
    case MODE_CLEANSE:   setScheme(PAL_PURPLE, PAL_RED);   break;  // all purple, middle red
  }
  Serial.printf("[mode] mode %u applied\n", currentMode);
}

void mqttCallback(char *topic, byte *payload, unsigned int length) {
  if (length == 0) return;
  if (strcmp(topic, TOPIC_PROPS) == 0) {
    switch ((char)payload[0]) {           // single ASCII byte A/B/C/D
      case 'A': currentMode = MODE_CONQUEROR; break;
      case 'B': currentMode = MODE_PROTECTOR; break;
      case 'C': currentMode = MODE_AEGIS;     break;
      case 'D': currentMode = MODE_CLEANSE;   break;
      default:  return;                    // unknown letter — hold the current mode
    }
    applyMode();
  } else if (strcmp(topic, TOPIC_VISOR) == 0) {
    Serial.printf("[visor] %.*s\n", length, (char *)payload);  // hook for finer control
  }
}

// =====================================================================
//  SETUP / LOOP
// =====================================================================

void setup() {
  for (int i = 0; i < 256; i++) {
    gtable[i] = (uint8_t)(255.0f * powf((float)i / 255.0f, 1.0f / GAMMA) + 0.5f);
  }

  // D4 ring chain DISABLED:
  // rings.begin();
  // rings.setBrightness(MAX_BRIGHTNESS);
  // rings.clear();
  // rings.show();

  if (!BREATH_ON_RING_CHAIN) {
    breath.begin();
    breath.setBrightness(MAX_BRIGHTNESS);
    breath.clear();
    breath.show();
  }

  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println(F("Skitarii visor — NeoPixel driver"));
  // Serial.printf("  chain buffer : %u px on GPIO%d%s",   // D4 ring chain DISABLED
  //               rings.numPixels(), PIN_RINGS,
  //               BREATH_ON_RING_CHAIN ? " (breath daisy-chained)" : "");
  Serial.printf("  breath strip : %u px on GPIO%d", breath.numPixels(), PIN_BREATH);
  Serial.printf("\n  brightness   : %u/255, gamma %.1f, frame %u ms\n",
                MAX_BRIGHTNESS, (double)GAMMA, FRAME_MS);
  Serial.printf("  breath       : %u ms period, floor %.2f\n",
                (unsigned)BREATH_PERIOD_MS, (double)BREATH_FLOOR);
  // Serial.printf("  wheel        : %u ms per LED step, %u ms per lap on the large ring\n",  // D4 ring chain DISABLED
  //               (unsigned)WHEEL_STEP_MS, (unsigned)(LARGE_LEDS * WHEEL_STEP_MS));

  for (uint8_t c = 0; c < CHANNEL_COUNT; c++) {
    const Channel &ch = kChannels[c];
    const bool palOk = ch.palette < PAL_COUNT;
    // A channel lives either in the ring buffer or, when the breathing strip is
    // on its own GPIO, in the breath controller at (start - RING_TOTAL). Testing
    // everything against BUFFER_SIZE false-flags the breath channel whenever
    // BREATH_ON_RING_CHAIN is false, so bound it against the controller that
    // actually owns those pixels.
    bool fits;
    if (BREATH_ON_RING_CHAIN) {
      fits = (ch.start + ch.count) <= BUFFER_SIZE;
    } else if (ch.start < RING_TOTAL) {
      fits = (ch.start + ch.count) <= RING_TOTAL;
    } else {
      fits = ((ch.start - RING_TOTAL) + ch.count) <= BREATH_LEDS;
    }
    const bool ok = fits && palOk;
    // Two ways a wheel comb goes wrong: `spokes` that do not divide the ring
    // count tears where it wraps, and a `width` reaching the slot length merges
    // adjacent groups into a solid ring.
    const int  slot   = (ch.spokes > 0 && (int)ch.count >= (int)ch.spokes)
                      ? (int)ch.count / (int)ch.spokes : 0;
    const bool tears  = (ch.style == STYLE_WHEEL) &&
                        ((ch.spokes == 0) || ((ch.count % ch.spokes) != 0));
    const bool merges = (ch.style == STYLE_WHEEL) && (slot > 0) &&
                        ((int)ch.width >= slot);
    Serial.printf("  channel %-7s start %3u count %2u style %u dir %+d pal %-4s reach %u heads %u spokes %u width %u%s\n",
                  ch.name, ch.start, ch.count, (unsigned)ch.style, (int)ch.dir,
                  palOk ? kPalettes[ch.palette].name : "???", (unsigned)ch.reach,
                  (unsigned)ch.heads, (unsigned)ch.spokes, (unsigned)ch.width,
                  !ok      ? "  <-- BAD CHANNEL (overflow or palette)"
                  : tears  ? "  <-- WARNING: spokes do not divide count, comb tears at the seam"
                  : merges ? "  <-- WARNING: width >= slot length, groups merge into a solid ring"
                           : "");
  }
  // --- boot state: PROTECTOR, live whether or not the broker answers ----
  currentMode = MODE_PROTECTOR;
  applyMode();

  // --- network: join the hotspot, arm the MQTT client ------------------
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  mqtt.setCallback(mqttCallback);
  mqtt.setServer(MQTT_HOST, MQTT_PORT);
  Serial.printf("  wifi        : %s (joining...)\n", WIFI_SSID);
  Serial.printf("  mqtt        : %s:%u  topics '%s', '%s'\n",
                MQTT_HOST, MQTT_PORT, TOPIC_PROPS, TOPIC_VISOR);
  Serial.println(F("  rendering."));
}

void loop() {
  const uint32_t now = millis();

  // --- network maintenance (every pass, non-blocking retries) ----------
  static uint32_t lastWifi = 0, lastMqtt = 0;
  if (WiFi.status() != WL_CONNECTED) {
    if (now - lastWifi >= WIFI_RETRY_MS) { WiFi.begin(WIFI_SSID, WIFI_PASS); lastWifi = now; }
  }
  if (WiFi.status() == WL_CONNECTED) {
    if (mqtt.connected()) {
      mqtt.loop();
    } else if (now - lastMqtt >= MQTT_RETRY_MS) {
      if (mqtt.connect(MQTT_CLIENT)) {
        mqtt.subscribe(TOPIC_PROPS);
        mqtt.subscribe(TOPIC_VISOR);
      }
      lastMqtt = now;
    }
  }

  // --- frame rendering (time-gated) ------------------------------------
  static uint32_t lastFrame = 0;
  if (now - lastFrame < FRAME_MS) return;
  lastFrame = now;

  // Absolute time, so every channel stays phase-locked without drift.
  for (uint8_t c = 0; c < CHANNEL_COUNT; c++) renderChannel(kChannels[c], now);
  flushLeds();
}
