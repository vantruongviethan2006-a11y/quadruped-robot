# Control Algorithm

The firmware runs a fixed **25 ms (40 Hz) control loop** on the ESP32. Each cycle: read commands → update autonomous behaviour → generate gait waveforms → stream debug data. Sensing is fully non-blocking, so the loop period never slips.

## Finite State Machine

Behaviour is managed by `currentMode` plus the `autoFollow` flag:

| State | Condition | Behaviour |
|---|---|---|
| Sit | `currentMode = '0'` | Legs interpolate to `sitAngles[]` via Smoothstep; neck centred at 90° |
| Stand | `currentMode = '1'` | `walkBlend` decays to 0; legs hold `standAngles[]` |
| Radar scan | `autoFollow`, no target | Stand still, cut hip PWM (channels 0, 2, 4, 6), sweep neck 35°–145° in ±3° steps |
| Follow | `autoFollow`, target ≤ 32 cm | Re-enable hips; forward / turn / hold / backward by distance zone |
| Manual | `autoFollow = false`, `'F' 'B' 'L' 'R'` | Neck fixed at 90°; execute Bluetooth commands directly |

Manual commands always take priority: the command buffer is checked first in every loop iteration, so the operator can seize control from autonomous mode instantly.

## Trot Gait Generation

Implemented in `updateSingleLeg()`:

- Diagonal pairs **(FR, RL)** at phase `φ` and **(FL, RR)** at phase `φ + π`.
- **Hip waveform:** `-cosf(legPhase) * walkDir * forwardHipSign`, amplitude 18.0° (front) / 23.08° (rear).
- **Knee lift:** positive half of `sinf(legPhase)` only, amplitude 23.08° — the foot lifts while swinging forward and stays at the stand angle while in stance.
- **Mirror compensation:** right-side servos (channels 0–3) and left-side servos (channels 4–7) are mounted as mirror images; `sideHipSign` / `sideKneeLiftSign` are `+1` on the right and `-1` on the left.
- **Differential steering:** turning scales leg amplitude per side (`leftScale` / `rightScale` = 0.3 / 1.2).
- **Motion blending:** all gait offsets are multiplied by `walkBlend ∈ [0, 1]` before being added to `standAngles[]`, ramping smoothly between standing and walking.
- **Posture transitions:** sit ↔ stand uses cubic Smoothstep `smoothT = t²(3 − 2t)` in 25 ms steps, avoiding current spikes from 8 servos moving at once.

## Non-Blocking Ultrasonic Sensing

- **Interrupt timing:** `echoISR` on GPIO 19 records `micros()` on the ECHO rising edge and computes pulse width on the falling edge — no `pulseIn()`, no blocking.
- **Sampling:** a new 10 µs TRIG pulse (GPIO 18) is issued every 60 ms via `millis()` scheduling.
- **Validity window:** only echo widths of 175–4660 µs (≈3–80 cm) are accepted; distance `d = t × 0.0343 / 2` cm.
- **Confirmation counter:** `detectCount` increments (max 5) for readings ≤ 32 cm and decrements otherwise; a target is trusted at `detectCount ≥ 2`, rejecting single spurious echoes.
- **EMA filter:** `filteredDistance = 0.6 × filteredDistance + 0.4 × rawDist` smooths readings while servos are under load.

## Radar Scan & Target Following

`updateAutoFollow()` coordinates the neck servo (channel 12) and the legs:

1. **Search** (no confirmed target): stand still; once `walkBlend` reaches 0, cut PWM to the 4 hip servos to save power and sweep the neck between 35° and 145°.
2. **Track** (target confirmed within 32 cm): restore hip PWM and decide by zone —
   - `< 10 cm`: walk backward (`'B'`)
   - `10–16 cm`: stand and hold safe distance (`'1'`)
   - `16–32 cm`: turn left if neck angle > 110°, turn right if < 70°, otherwise walk forward (`'F'`); ease the neck back toward 90°.

## Bluetooth Protocol

Bluetooth Classic SPP, device name **`ALBERT_DOG`**, 115200 baud. Commands are single ASCII characters, read event-driven from `SerialBT` (USB Serial accepts the same commands for bench testing):

`0` sit · `1` stand · `F` forward · `B` backward · `L` left · `R` right · `A` autonomous toggle · `+`/`-` step amplitude · `I` reset amplitude

## Debugging

`printPlotterData()` streams hip (Servo0) and knee (Servo1) pulse values to the Arduino Serial Plotter at 115200 baud every cycle, making the gait waveforms directly observable and tunable.
