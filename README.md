# Pico Piezo Drum Pad

Three piezo discs mounted 120° apart under one pad, read by a Raspberry Pi Pico.
The Pico appears as a USB‑MIDI device and sends drum notes with velocity.
It estimates the hit position, so the center and three edge zones can play different notes.

## Parts

| Qty | Part |
|----|------|
| 1 | Raspberry Pi Pico (or Pico W / Pico 2) |
| 3 | Piezo discs (27–35 mm) |
| 3 | 1 MΩ resistor (load / discharge) |
| 3 | 1 kΩ–4.7 kΩ resistor (series current limit) |
| 6 | Schottky diodes, e.g. BAT85 / BAT43 / 1N5817 (clamp) |
| – | Foam, a stiff pad top (plywood/MDF/acrylic), rubber or mesh head |

*Alternative to the 6 diodes:* one 3.3 V Zener diode per channel from the ADC node to AGND
(cathode to the ADC node). Schottky clamps are preferred.

## Wiring (repeat for each piezo)

```
                         R_series 1k
 Piezo RED (+) ───┬──────/\/\/\──────┬──────────────► GPIO (ADC pin)
                  │                  │
                  │                  ├──▶|── 3V3        D1: anode = ADC node, cathode = 3V3 (pin 36)
               R_load 1M             │
                  │                  └──|◀── AGND       D2: anode = AGND, cathode = ADC node
                  │
 Piezo BLACK (–) ─┴─────────────────────────────────► AGND (pin 33)
```

| Piezo | Pico GPIO | Physical pin | Mounted at |
|-------|-----------|--------------|------------|
| Piezo 0 | GP26 / ADC0 | 31 | 90° (top) |
| Piezo 1 | GP27 / ADC1 | 32 | 210° (lower left) |
| Piezo 2 | GP28 / ADC2 | 34 | 330° (lower right) |
| All grounds | AGND | 33 | – |
| Clamp diodes (top) | 3V3(OUT) | 36 | – |

Notes:
* **Use AGND (pin 33)** for piezo grounds. It's quieter than the digital GND pins.
* A piezo can output tens of volts on a hard hit. The diodes and series resistor protect the
  ADC, so **don't skip them**.
* The 1 MΩ resistor sets how sensitive the pad is and how quickly the signal decays. If hard
  hits saturate (velocity always 127), try 470 kΩ. For more sensitivity, try 2.2 MΩ.

## Mechanical layout

```
            Piezo 0 (90°)
                 ●
                / \
               /   \
              /  ✕  \        ✕ = pad center
             /       \
            ●─────────●
   Piezo 1 (210°)   Piezo 2 (330°)
```

* Put the piezos on a circle about ½–⅔ of the pad radius, exactly 120° apart.
* Glue the piezo **brass side** to the underside of the stiff pad top, or press it on with a
  small foam cone. Don't glue it hard to the base as well.
* Isolate the pad top from the base/frame with foam so vibrations don't leak between sensors
  or other pads.
* A stiff, light top gives the best position sensing. Thick rubber damps the differences between sensors.

## Software setup

1. Download the CircuitPython UF2 for your board from https://circuitpython.org
   (Raspberry Pi Pico, Pico W, or Pico 2).
2. Hold **BOOTSEL**, plug the Pico in, and drag the UF2 onto the `RPI-RP2` drive.
3. A `CIRCUITPY` drive appears. Copy `code.py` onto it.
4. The Pico now shows up as a USB MIDI input in your DAW or drum software.
   No extra libraries are needed.

Leave the pad untouched for the first second after power-up while the baseline is measured.

### C++ version (recommended for best timing): `pico_drum_pad/pico_drum_pad.ino`

The C++ version reads each piezo 50,000 times per second on the Pico's second core, so it catches
every peak. It never pauses for memory cleanup, so timing stays steady. It also ignores the pad's
ringing after a hit, which allows fast rolls without double triggers.

1. Install the Arduino IDE (2.x).
2. *File > Preferences > Additional boards manager URLs*, add:
   `https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json`
3. *Boards Manager*: install **Raspberry Pi Pico/RP2040/RP2350** (by Earle F. Philhower).
4. *Library Manager*: install **MIDI Library** (by Francois Best).
5. *Tools > Board*: Raspberry Pi Pico (or Pico W / Pico 2).
   *Tools > USB Stack*: **Adafruit TinyUSB**. This setting is required for USB-MIDI.
6. Open `pico_drum_pad/pico_drum_pad.ino` and click Upload. For the first upload, hold BOOTSEL while
   plugging in the Pico.
7. Open the Serial Monitor (115200) to see the debug output for each hit.

The wiring is the same for both versions. In the C++ version, `THRESHOLD` and `VEL_MAX_PEAK` are
**12-bit** values (0–4095), so they are 16× smaller than in the Python version.
`overruns` in the debug output should stay at 0. If it doesn't, lower `SAMPLE_RATE_PER_CH`.

## Web configuration page (C++ version)

Open `config/drum_pad_config.html` in **Chrome or Edge** (double-click it), and allow MIDI access
when the browser asks. It connects to the pad automatically and shows:

* a live view of where you hit the pad, with zones, velocity and note
* level meters for each piezo, with the threshold and clipping level
* a hit log with the time since the previous hit (possible double triggers are highlighted)
* every setting, applied to the pad immediately as you move the sliders
* calibration helpers for the threshold, the piezo gains and the velocity range

Click **Save to pad** to store the settings in the Pico's flash. Settings that aren't saved
are lost when the pad is unplugged.

Windows lets only one program use a MIDI port at a time, so close your DAW or MIDI monitor while
the page is connected. If the browser blocks MIDI on a local file, run `python -m http.server`
in the `config` folder and open `http://localhost:8000/drum_pad_config.html`.

The page talks to the pad with SysEx messages (manufacturer ID `0x7D`, device `0x50`). The
protocol is described at the top of `pico_drum_pad.ino`.

## Tuning (open the serial console, e.g. in Thonny or Mu, with `DEBUG = True`)

Each hit prints something like:
```
peaks=[12034, 8120, 7650]  r=0.18  ang= 92  center  note=38 vel=71
```

1. **THRESHOLD**: raise it if you get ghost triggers, lower it if soft hits are missed.
2. **GAIN**: tap the exact center several times and adjust the three gains until the
   peaks are about equal (r close to 0).
3. **CENTER_RADIUS**: hit the center and the edges, watch `r`, and set this between the two.
4. **VEL_MAX_PEAK**: hit as hard as you play, and set this a little below the peak value.
5. **VEL_CURVE**: below 1 makes soft hits louder, above 1 makes them quieter.
6. **MASK_MS**: raise it if one hit triggers twice. Lower it for fast rolls.
7. **ZONE_NOTES / CENTER_NOTE**: General MIDI drum note numbers (channel 10).
   Set `USE_ZONES = False` for a simple single-note pad.

When it's tuned, set `DEBUG = False` for slightly lower latency.

## How position sensing works

Each piezo has a direction vector (its mounting angle). The hit position is the
amplitude-weighted average of the three vectors:

* Equal amplitudes → the vectors cancel → radius ≈ 0 → **center**
* One piezo much louder → the result points toward it → **edge zone of that piezo**

This gives a reliable center vs. 3‑zone split. Exact X/Y coordinates would need
time-of-arrival measurement at MHz sample rates, which the Pico's ADC can't do in Python.
