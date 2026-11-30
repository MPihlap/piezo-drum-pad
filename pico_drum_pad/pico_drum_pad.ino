// Pico Piezo Drum Pad - C++ version with web configuration
// Board core : "Raspberry Pi Pico/RP2040/RP2350" by Earle Philhower (arduino-pico)
// USB stack  : Tools > USB Stack > "Adafruit TinyUSB"
// Library    : "MIDI Library" by Francois Best (Library Manager)
//
// Core 1: ADC free-running in round-robin over GP26/27/28 at 50 kHz per
//         channel, hit detection + peak capture. Never blocks.
// Core 0: USB-MIDI output, hit position / velocity math, note-offs,
//         settings (stored in flash) and the SysEx protocol used by
//         config/drum_pad_config.html.
//
// All tunable settings live in the PDEF table below (defaults + limits).
// Change them from the web page; edit the defaults here only if you want
// different factory settings.

#include <Arduino.h>
#include <Adafruit_TinyUSB.h>
#include <MIDI.h>
#include <EEPROM.h>
#include "hardware/adc.h"
#include "pico/util/queue.h"

#define FW_VERSION 2
static const uint32_t SAMPLE_RATE_PER_CH = 50000;  // Hz per piezo (fixed)

// ============================================================== settings
// IDs are part of the SysEx protocol - keep in sync with the web page.
enum : uint8_t {
  P_THRESHOLD,      // counts above baseline to start a hit (12-bit ADC)
  P_VEL_MAX,        // peak that maps to velocity 127
  P_VEL_CURVE,      // x100: <100 = soft hits louder, >100 = quieter
  P_SCAN_US,        // peak capture window
  P_MASK_US,        // hard lockout after a hit
  P_RETRIG_PCT,     // new hit must exceed this % of the previous peak...
  P_DECAY_SHIFT,    // ...decaying over ~2^n samples
  P_NOTE_LEN_MS,
  P_MIDI_CH,        // 1..16
  P_USE_ZONES,      // 0 = always center note
  P_CENTER_RADIUS,  // x1000
  P_CENTER_NOTE,
  P_ZONE_NOTE0, P_ZONE_NOTE1, P_ZONE_NOTE2,
  P_GAIN0, P_GAIN1, P_GAIN2,     // x1000
  P_ANGLE0, P_ANGLE1, P_ANGLE2,  // degrees
  P_DEBUG,          // 1 = print hits to the serial port
  NUM_PARAMS
};

struct ParamDef { int32_t min, max, def; };
static const ParamDef PDEF[NUM_PARAMS] = {
  {10, 4000, 120},        // P_THRESHOLD
  {100, 4095, 2800},      // P_VEL_MAX
  {20, 300, 60},          // P_VEL_CURVE
  {200, 10000, 2000},     // P_SCAN_US
  {1000, 100000, 15000},  // P_MASK_US
  {0, 100, 40},           // P_RETRIG_PCT
  {6, 14, 10},            // P_DECAY_SHIFT
  {10, 2000, 60},         // P_NOTE_LEN_MS
  {1, 16, 10},            // P_MIDI_CH
  {0, 1, 1},              // P_USE_ZONES
  {0, 1000, 250},         // P_CENTER_RADIUS
  {0, 127, 38},           // P_CENTER_NOTE  Acoustic snare
  {0, 127, 40},           // P_ZONE_NOTE0   Electric snare
  {0, 127, 37},           // P_ZONE_NOTE1   Side stick
  {0, 127, 39},           // P_ZONE_NOTE2   Hand clap
  {100, 5000, 1000},      // P_GAIN0
  {100, 5000, 1000},      // P_GAIN1
  {100, 5000, 1000},      // P_GAIN2
  {0, 359, 90},           // P_ANGLE0
  {0, 359, 210},          // P_ANGLE1
  {0, 359, 330},          // P_ANGLE2
  {0, 1, 1},              // P_DEBUG
};

static int32_t P[NUM_PARAMS];       // live settings
static int32_t Psaved[NUM_PARAMS];  // what is stored in flash
static bool configFromFlash = false;

// ============================================================ SysEx ids
static const uint8_t SX_MFR = 0x7D;  // "non-commercial" manufacturer ID
static const uint8_t SX_DEV = 0x50;  // identifies this device
enum : uint8_t {
  CMD_HELLO = 0x01,     // -> INFO + CONFIG
  CMD_SET = 0x02,       // id, value(21 bit) -> CONFIG
  CMD_SAVE = 0x03,      // -> SAVED + CONFIG
  CMD_DEFAULTS = 0x04,  // -> CONFIG
  CMD_MONITOR = 0x05,   // on/off; must be repeated every <5 s to stay on
  CMD_REVERT = 0x06,    // reload from flash -> CONFIG
  RSP_INFO = 0x10,
  RSP_CONFIG = 0x11,
  RSP_HIT = 0x12,
  RSP_SAVED = 0x13,
  RSP_LEVELS = 0x14,
};

// ========================================================== shared state
struct Hit {
  uint16_t peak[3];
  uint32_t tUs;
};

static queue_t hitQ;
static volatile bool queueReady = false;
static volatile bool core1Ready = false;
static volatile uint32_t adcOverruns = 0;
static volatile bool ignoreNextOverrun = false;
static volatile uint16_t levelMax[3];  // for live meters, reset by core 0
static uint16_t baseline[3];

// Copies of settings used by core 1 (written by core 0, 32-bit atomic)
static volatile uint32_t c1Threshold, c1ScanSamples, c1MaskSamples;
static volatile uint32_t c1RetrigPct, c1DecayShift;

// ================================================================ core 1
static void adcRestart() {
  adc_run(false);
  while (!(adc_hw->cs & ADC_CS_READY_BITS)) tight_loop_contents();
  adc_fifo_drain();
  adc_hw->fcs |= ADC_FCS_OVER_BITS | ADC_FCS_UNDER_BITS;  // write-1-to-clear
  adc_select_input(0);  // round robin restarts at channel 0 -> keeps order
  adc_run(true);
}

// Reads one sample from each channel, in order 0,1,2.
static inline void readTriple(uint16_t v[3]) {
  if (adc_hw->fcs & ADC_FCS_OVER_BITS) {  // FIFO overflowed: order unknown
    adcRestart();
    if (ignoreNextOverrun) ignoreNextOverrun = false;  // caused by a flash save
    else adcOverruns++;
  }
  v[0] = adc_fifo_get_blocking() & 0x0FFF;
  v[1] = adc_fifo_get_blocking() & 0x0FFF;
  v[2] = adc_fifo_get_blocking() & 0x0FFF;
}

void setup1() {
  while (!queueReady) tight_loop_contents();

  adc_init();
  adc_gpio_init(26);
  adc_gpio_init(27);
  adc_gpio_init(28);
  adc_set_round_robin(0b00111);
  adc_fifo_setup(true, false, 1, false, false);
  // ADC clock is 48 MHz; one conversion every (1 + div) cycles.
  adc_set_clkdiv(48000000.0f / (SAMPLE_RATE_PER_CH * 3) - 1.0f);

  delay(300);  // let the inputs settle - don't touch the pad
  adcRestart();

  uint32_t sum[3] = {0, 0, 0};
  const uint32_t N = 4096;
  uint16_t v[3];
  for (uint32_t i = 0; i < N; i++) {
    readTriple(v);
    sum[0] += v[0]; sum[1] += v[1]; sum[2] += v[2];
  }
  for (int i = 0; i < 3; i++) baseline[i] = sum[i] / N;
  adcOverruns = 0;
  core1Ready = true;
}

void loop1() {
  enum { IDLE, SCAN, MASK } state = IDLE;
  uint32_t n = 0, mark = 0, tStart = 0;
  uint32_t dynThr = 0;  // retrigger threshold, Q16 fixed point
  uint16_t peak[3] = {0, 0, 0};
  uint16_t raw[3];
  uint16_t v[3];

  for (;;) {  // never return: keeps the sampling loop tight
    readTriple(raw);
    n++;

    uint16_t m = 0;
    for (int i = 0; i < 3; i++) {
      int32_t x = (int32_t)raw[i] - baseline[i];
      v[i] = x > 0 ? (uint16_t)x : 0;
      if (v[i] > m) m = v[i];
      if (v[i] > levelMax[i]) levelMax[i] = v[i];
    }
    dynThr -= dynThr >> c1DecayShift;

    switch (state) {
      case IDLE: {
        uint32_t thr = dynThr >> 16;
        if (thr < c1Threshold) thr = c1Threshold;
        if (m >= thr) {
          peak[0] = v[0]; peak[1] = v[1]; peak[2] = v[2];
          mark = n;
          tStart = micros();
          state = SCAN;
        }
        break;
      }
      case SCAN:
        for (int i = 0; i < 3; i++)
          if (v[i] > peak[i]) peak[i] = v[i];
        if (n - mark >= c1ScanSamples) {
          Hit h;
          uint16_t pm = 0;
          for (int i = 0; i < 3; i++) {
            h.peak[i] = peak[i];
            if (peak[i] > pm) pm = peak[i];
          }
          h.tUs = tStart;
          queue_try_add(&hitQ, &h);  // drops the hit if core 0 is stuck
          dynThr = ((uint32_t)pm * c1RetrigPct / 100) << 16;
          mark = n;
          state = MASK;
        }
        break;
      case MASK:
        if (n - mark >= c1MaskSamples) state = IDLE;
        break;
    }
  }
}

// ================================================================ core 0
Adafruit_USBD_MIDI usbMidi;
MIDI_CREATE_INSTANCE(Adafruit_USBD_MIDI, usbMidi, MIDI);

static float gainF[3], cosT[3], sinT[3];
static bool monitorOn = false;
static uint32_t lastHeartbeatMs = 0, lastLevelsMs = 0;
static uint32_t lastHitUs = 0;
static bool haveLastHit = false;

struct PendingOff {
  bool active;
  uint8_t note, ch;
  uint32_t at;
};
static PendingOff offs[8];

// ------------------------------------------------------------ settings
static int32_t clampParam(uint8_t id, int32_t v) {
  if (v < PDEF[id].min) return PDEF[id].min;
  if (v > PDEF[id].max) return PDEF[id].max;
  return v;
}

static void applyParams() {
  c1Threshold = P[P_THRESHOLD];
  uint32_t s = (uint64_t)P[P_SCAN_US] * SAMPLE_RATE_PER_CH / 1000000;
  c1ScanSamples = s ? s : 1;
  c1MaskSamples = (uint64_t)P[P_MASK_US] * SAMPLE_RATE_PER_CH / 1000000;
  c1RetrigPct = P[P_RETRIG_PCT];
  c1DecayShift = P[P_DECAY_SHIFT];
  for (int i = 0; i < 3; i++) {
    gainF[i] = P[P_GAIN0 + i] / 1000.0f;
    float a = P[P_ANGLE0 + i] * PI / 180.0f;
    cosT[i] = cosf(a);
    sinT[i] = sinf(a);
  }
}

static void loadDefaults() {
  for (int i = 0; i < NUM_PARAMS; i++) P[i] = PDEF[i].def;
}

static const uint32_t CFG_MAGIC = 0x50445032;  // "PDP2"
struct Stored {
  uint32_t magic;
  uint32_t count;
  int32_t p[NUM_PARAMS];
  uint32_t check;
};

static uint32_t checksum(const int32_t* p) {
  uint32_t h = 2166136261u;  // FNV-1a
  for (int i = 0; i < NUM_PARAMS; i++) {
    h ^= (uint32_t)p[i];
    h *= 16777619u;
  }
  return h;
}

static bool loadConfig() {
  Stored s;
  EEPROM.get(0, s);
  if (s.magic != CFG_MAGIC || s.count != NUM_PARAMS || s.check != checksum(s.p))
    return false;
  for (int i = 0; i < NUM_PARAMS; i++) P[i] = clampParam(i, s.p[i]);
  return true;
}

static bool saveConfig() {
  Stored s;
  s.magic = CFG_MAGIC;
  s.count = NUM_PARAMS;
  memcpy(s.p, P, sizeof(P));
  s.check = checksum(s.p);
  EEPROM.put(0, s);
  ignoreNextOverrun = true;  // core 1 is paused during the flash write
  bool ok = EEPROM.commit();
  if (ok) {
    memcpy(Psaved, P, sizeof(P));
    configFromFlash = true;
  }
  return ok;
}

static bool isDirty() { return memcmp(P, Psaved, sizeof(P)) != 0; }

// ---------------------------------------------------------------- SysEx
static inline void put14(uint8_t* b, unsigned& i, uint32_t v) {
  if (v > 16383) v = 16383;
  b[i++] = v & 0x7F;
  b[i++] = (v >> 7) & 0x7F;
}
static inline void put21(uint8_t* b, unsigned& i, uint32_t v) {
  b[i++] = v & 0x7F;
  b[i++] = (v >> 7) & 0x7F;
  b[i++] = (v >> 14) & 0x7F;
}
static inline uint32_t get21(const uint8_t* a) {
  return (uint32_t)(a[0] & 0x7F) | ((uint32_t)(a[1] & 0x7F) << 7) |
         ((uint32_t)(a[2] & 0x7F) << 14);
}

static unsigned sxHeader(uint8_t* b, uint8_t cmd) {
  b[0] = SX_MFR;
  b[1] = SX_DEV;
  b[2] = cmd;
  return 3;
}

static void sendInfo() {
  uint8_t b[24];
  unsigned i = sxHeader(b, RSP_INFO);
  b[i++] = FW_VERSION;
  for (int c = 0; c < 3; c++) put14(b, i, baseline[c]);
  put14(b, i, adcOverruns);
  put14(b, i, SAMPLE_RATE_PER_CH / 1000);
  b[i++] = configFromFlash ? 1 : 0;
  MIDI.sendSysEx(i, b, false);
}

static void sendConfig() {
  uint8_t b[8 + NUM_PARAMS * 3];
  unsigned i = sxHeader(b, RSP_CONFIG);
  b[i++] = NUM_PARAMS;
  b[i++] = isDirty() ? 1 : 0;
  for (int p = 0; p < NUM_PARAMS; p++) put21(b, i, (uint32_t)P[p]);
  MIDI.sendSysEx(i, b, false);
}

static void sendSaved(bool ok) {
  uint8_t b[8];
  unsigned i = sxHeader(b, RSP_SAVED);
  b[i++] = ok ? 1 : 0;
  MIDI.sendSysEx(i, b, false);
}

static void sendLevels() {
  uint8_t b[16];
  unsigned i = sxHeader(b, RSP_LEVELS);
  for (int c = 0; c < 3; c++) {
    uint16_t v = levelMax[c];
    levelMax[c] = 0;
    put14(b, i, v);
  }
  put14(b, i, adcOverruns);
  MIDI.sendSysEx(i, b, false);
}

static void onSysEx(byte* d, unsigned n) {
  // d[0] = 0xF0, d[n-1] = 0xF7
  if (n < 5 || d[1] != SX_MFR || d[2] != SX_DEV) return;
  uint8_t cmd = d[3];
  const uint8_t* a = d + 4;
  unsigned len = n - 5;

  switch (cmd) {
    case CMD_HELLO:
      sendInfo();
      sendConfig();
      break;
    case CMD_SET:
      if (len >= 4 && a[0] < NUM_PARAMS) {
        P[a[0]] = clampParam(a[0], (int32_t)get21(a + 1));
        applyParams();
      }
      sendConfig();
      break;
    case CMD_SAVE:
      sendSaved(saveConfig());
      sendConfig();
      break;
    case CMD_DEFAULTS:
      loadDefaults();
      applyParams();
      sendConfig();
      break;
    case CMD_REVERT:
      memcpy(P, Psaved, sizeof(P));
      applyParams();
      sendConfig();
      break;
    case CMD_MONITOR:
      monitorOn = len > 0 && a[0];
      lastHeartbeatMs = millis();
      break;
  }
}

// ----------------------------------------------------------------- notes
static uint8_t velocityFrom(float peak) {
  float th = P[P_THRESHOLD];
  float span = (float)P[P_VEL_MAX] - th;
  float x = span > 0 ? (peak - th) / span : 1.0f;
  if (x < 0) x = 0;
  if (x > 1) x = 1;
  int v = 1 + (int)(126.0f * powf(x, P[P_VEL_CURVE] / 100.0f));
  return (uint8_t)constrain(v, 1, 127);
}

static int findPending(uint8_t note, uint8_t ch) {
  for (int i = 0; i < 8; i++)
    if (offs[i].active && offs[i].note == note && offs[i].ch == ch) return i;
  return -1;
}

static void playNote(uint8_t note, uint8_t vel, uint8_t ch) {
  uint32_t at = millis() + P[P_NOTE_LEN_MS];
  int slot = findPending(note, ch);
  if (slot >= 0) {
    MIDI.sendNoteOff(note, 0, ch);  // retrigger
  } else {
    for (int i = 0; i < 8 && slot < 0; i++)
      if (!offs[i].active) slot = i;
    if (slot < 0) {  // table full: release slot 0 now
      MIDI.sendNoteOff(offs[0].note, 0, offs[0].ch);
      slot = 0;
    }
  }
  MIDI.sendNoteOn(note, vel, ch);
  offs[slot] = {true, note, ch, at};
  digitalWrite(LED_BUILTIN, HIGH);
}

static void handleHit(const Hit& h) {
  float w[3], total = 0, wmax = 0;
  int nearest = 0;
  for (int i = 0; i < 3; i++) {
    w[i] = h.peak[i] * gainF[i];
    total += w[i];
    if (w[i] > wmax) { wmax = w[i]; nearest = i; }
  }

  // Amplitude-weighted centroid of the three sensor directions
  float r = 0, ang = 0;
  if (total > 0) {
    float x = (w[0] * cosT[0] + w[1] * cosT[1] + w[2] * cosT[2]) / total;
    float y = (w[0] * sinT[0] + w[1] * sinT[1] + w[2] * sinT[2]) / total;
    r = sqrtf(x * x + y * y);
    ang = atan2f(y, x) * 180.0f / PI;
    if (ang < 0) ang += 360.0f;
  }

  bool center = !P[P_USE_ZONES] || r * 1000.0f < P[P_CENTER_RADIUS];
  uint8_t zone = center ? 3 : nearest;
  uint8_t note = center ? P[P_CENTER_NOTE] : P[P_ZONE_NOTE0 + nearest];
  uint8_t vel = velocityFrom(wmax);
  playNote(note, vel, P[P_MIDI_CH]);

  uint32_t dtMs = haveLastHit ? (h.tUs - lastHitUs) / 1000 : 16383;
  lastHitUs = h.tUs;
  haveLastHit = true;

  if (monitorOn) {
    uint8_t b[24];
    unsigned i = sxHeader(b, RSP_HIT);
    for (int c = 0; c < 3; c++) put14(b, i, h.peak[c]);
    put14(b, i, (uint32_t)(r * 1000.0f + 0.5f));
    put14(b, i, (uint32_t)(ang + 0.5f) % 360);
    b[i++] = zone;
    b[i++] = note;
    b[i++] = vel;
    put14(b, i, dtMs);
    MIDI.sendSysEx(i, b, false);
  }

  if (P[P_DEBUG] && Serial) {
    static const char* ZN[4] = {"edge 0", "edge 1", "edge 2", "center"};
    Serial.printf("peaks=[%4d %4d %4d]  r=%.2f  ang=%3d  %-6s note=%d vel=%d  dt=%lums  base=[%d %d %d]  overruns=%lu\n",
                  h.peak[0], h.peak[1], h.peak[2], r, (int)ang, ZN[zone], note, vel,
                  (unsigned long)dtMs, baseline[0], baseline[1], baseline[2],
                  (unsigned long)adcOverruns);
  }
}

// ------------------------------------------------------------ setup/loop
void setup() {
  EEPROM.begin(256);
  configFromFlash = loadConfig();
  if (!configFromFlash) loadDefaults();
  memcpy(Psaved, P, sizeof(P));
  applyParams();

  queue_init(&hitQ, sizeof(Hit), 16);
  queueReady = true;

  if (!TinyUSBDevice.isInitialized()) TinyUSBDevice.begin(0);
  usbMidi.setStringDescriptor("Piezo Drum Pad");
  MIDI.begin(MIDI_CHANNEL_OMNI);
  MIDI.turnThruOff();
  MIDI.setHandleSystemExclusive(onSysEx);
  Serial.begin(115200);

  // Re-enumerate so the host sees the MIDI interface
  if (TinyUSBDevice.mounted()) {
    TinyUSBDevice.detach();
    delay(10);
    TinyUSBDevice.attach();
  }

  pinMode(LED_BUILTIN, OUTPUT);
  while (!core1Ready) delay(1);
}

void loop() {
#ifdef TINYUSB_NEED_POLLING_TASK
  TinyUSBDevice.task();
#endif
  while (MIDI.read()) {}  // handles incoming SysEx

  Hit h;
  while (queue_try_remove(&hitQ, &h)) handleHit(h);

  uint32_t now = millis();

  if (monitorOn) {
    if (now - lastHeartbeatMs > 5000) {
      monitorOn = false;  // page closed
    } else if (now - lastLevelsMs >= 33) {
      lastLevelsMs = now;
      sendLevels();
    }
  }

  bool any = false;
  for (int i = 0; i < 8; i++) {
    if (!offs[i].active) continue;
    if ((int32_t)(now - offs[i].at) >= 0) {
      MIDI.sendNoteOff(offs[i].note, 0, offs[i].ch);
      offs[i].active = false;
    } else {
      any = true;
    }
  }
  if (!any) digitalWrite(LED_BUILTIN, LOW);
}
