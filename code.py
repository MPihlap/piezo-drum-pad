# Pico Piezo Drum Pad  (CircuitPython)
# Three piezos 120 degrees apart under one pad -> USB-MIDI drum notes.
# Estimates hit position from the relative piezo amplitudes, so the
# center and three edge zones can trigger different notes.

import time
import math
import board
import analogio
import digitalio
import usb_midi

# ------------------------------------------------------------------ config
PINS = (board.GP26, board.GP27, board.GP28)

# Angle (degrees) at which each piezo is mounted, as seen from above.
SENSOR_ANGLES = (90, 210, 330)

# Per-sensor gain trim: piezos vary a lot. Tap the exact center and adjust
# until DEBUG shows roughly equal values for all three.
GAIN = (1.0, 1.0, 1.0)

THRESHOLD = 2000        # raw ADC counts (0..65535) above baseline to count as a hit
SCAN_MS = 3             # how long to capture the peak after the threshold is crossed
MASK_MS = 40            # ignore new hits for this long (prevents double triggers)
NOTE_LEN_MS = 60        # how long before note-off is sent

VEL_MAX_PEAK = 45000    # peak value that maps to velocity 127
VEL_CURVE = 0.6         # <1 = more sensitive to soft hits, >1 = less

MIDI_CHANNEL = 10       # 10 = General MIDI drums

USE_ZONES = True        # False -> always play CENTER_NOTE
CENTER_RADIUS = 0.25    # hits with a smaller radius count as "center" (tune with DEBUG)
CENTER_NOTE = 38        # Acoustic snare
ZONE_NOTES = (40, 37, 39)  # notes for hits nearest to piezo 0, 1, 2
                           # (electric snare, side stick, hand clap)

DEBUG = True            # print peaks / position / note over the serial console
# -------------------------------------------------------------------------

adcs = [analogio.AnalogIn(p) for p in PINS]
midi_out = usb_midi.ports[1]
ch = (MIDI_CHANNEL - 1) & 0x0F

try:
    led = digitalio.DigitalInOut(board.LED)
    led.direction = digitalio.Direction.OUTPUT
except Exception:
    led = None

cos_t = [math.cos(math.radians(a)) for a in SENSOR_ANGLES]
sin_t = [math.sin(math.radians(a)) for a in SENSOR_ANGLES]

SCAN_NS = SCAN_MS * 1_000_000
MASK_NS = MASK_MS * 1_000_000
NOTE_NS = NOTE_LEN_MS * 1_000_000


def measure_baseline(samples=300):
    """Average the idle reading of each input (ADC offset + noise)."""
    sums = [0, 0, 0]
    for _ in range(samples):
        for i in range(3):
            sums[i] += adcs[i].value
    return [s // samples for s in sums]


def note_on(note, vel):
    midi_out.write(bytes((0x90 | ch, note, vel)))


def note_off(note):
    midi_out.write(bytes((0x80 | ch, note, 0)))


def velocity_from(peak):
    span = VEL_MAX_PEAK - THRESHOLD
    x = (peak - THRESHOLD) / span if span > 0 else 1.0
    x = min(max(x, 0.0), 1.0)
    return max(1, min(127, 1 + int(126 * (x ** VEL_CURVE))))


def locate(w):
    """Amplitude-weighted centroid of the three sensor directions.
    Returns (radius 0..1, angle in degrees, index of nearest sensor)."""
    total = w[0] + w[1] + w[2]
    if total <= 0:
        return 0.0, 0.0, 0
    x = (w[0] * cos_t[0] + w[1] * cos_t[1] + w[2] * cos_t[2]) / total
    y = (w[0] * sin_t[0] + w[1] * sin_t[1] + w[2] * sin_t[2]) / total
    r = math.sqrt(x * x + y * y)
    ang = math.degrees(math.atan2(y, x)) % 360
    nearest = w.index(max(w))
    return r, ang, nearest


print("Measuring baseline - don't touch the pad...")
time.sleep(0.5)
base = measure_baseline()
print("Baseline:", base)
print("Ready.")

pending_offs = []   # list of (time_ns, note)
mask_until = 0

while True:
    now = time.monotonic_ns()

    # Send any note-offs that are due
    if pending_offs:
        keep = []
        for t, n in pending_offs:
            if now >= t:
                note_off(n)
            else:
                keep.append((t, n))
        pending_offs = keep
        if led and not pending_offs:
            led.value = False

    if now < mask_until:
        continue

    v0 = adcs[0].value - base[0]
    v1 = adcs[1].value - base[1]
    v2 = adcs[2].value - base[2]
    if v0 < THRESHOLD and v1 < THRESHOLD and v2 < THRESHOLD:
        continue

    # Hit detected: capture the peak of each channel over a short window
    peaks = [v0, v1, v2]
    end = now + SCAN_NS
    while time.monotonic_ns() < end:
        for i in range(3):
            x = adcs[i].value - base[i]
            if x > peaks[i]:
                peaks[i] = x

    w = [max(0, peaks[i]) * GAIN[i] for i in range(3)]
    vel = velocity_from(max(w))
    r, ang, nearest = locate(w)

    if not USE_ZONES or r < CENTER_RADIUS:
        note = CENTER_NOTE
        zone = "center"
    else:
        note = ZONE_NOTES[nearest]
        zone = "edge %d" % nearest

    note_on(note, vel)
    pending_offs.append((time.monotonic_ns() + NOTE_NS, note))
    if led:
        led.value = True

    if DEBUG:
        print("peaks=%s  r=%.2f  ang=%3d  %-7s note=%d vel=%d"
              % ([int(p) for p in w], r, ang, zone, note, vel))

    mask_until = time.monotonic_ns() + MASK_NS
