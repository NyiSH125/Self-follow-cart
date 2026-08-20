# Hardware unknowns

Open decisions, what the firmware currently assumes, and what it costs to
change. Ordered by how expensive the change gets if it is made late.

---

## 1. UWB module and part number — **decide before ordering**

**Assumed:** two anchors on the cart reporting range to one tag, bearing derived
from the range difference between them, anchor baseline `UWB_BASELINE_M = 0.16`.

**Not written yet:** the driver. `src/hal/UwbHw.h` ships a stub and a
serial-injection double, deliberately — the DW3000 API differs enough between
vendors that guessing wrong would cost more than waiting.

**What the choice affects:**

| Option | Transport | Bearing | Impact |
|---|---|---|---|
| Makerfabs / Ai-Thinker ESP32-UWB | each anchor has its own ESP32; cart talks UART or ESP-NOW | range difference | new transport code, `UwbSample` unchanged |
| Qorvo DWM3000EVB | raw SPI from the cart's ESP32 | range difference | fits `pins.h` as drawn |
| PDoA / AoA-capable board | SPI | real angle | `UwbFix::setBearingDirect()`, two-anchor geometry unused |

**The bearing problem, concretely.** With a 16 cm baseline, a tag swinging
through a full 90° only changes the range difference by 16 cm — and DW3000
ranging noise is ±5–10 cm. The signal is barely above the noise. Mitigations
already in the code:

- bearing is heavily EMA-filtered (`UWB_BEARING_EMA_ALPHA = 0.20`), so it lags
- a range difference exceeding the baseline is geometrically impossible and is
  rejected as multipath, dropping bearing while keeping range
- `UwbFix::side()` exposes coarse LEFT / CENTRE / RIGHT, which is the honest
  resolution of this method

**Two things that would help, cheaply:** widen the anchor baseline as far as the
chassis allows (bearing resolution scales with it directly), and mount the
anchors with clear line of sight, not behind the payload.

**Recommendation:** if bearing quality turns out to matter — and on a follow-me
cart it does — an AoA board is the single highest-leverage BOM change available.
The interface already supports it.

---

## 2. Wheel diameter, gear ratio, encoder CPR

**Assumed:** `WHEEL_DIAMETER_M = 0.065`, `WHEEL_BASE_M = 0.145`,
`ENCODER_TICKS_PER_REV = 1320` (11 CPR × 30:1 × 4).

**Why this is currently cheap to change:** the control loop works in *normalized
effort* (−1…1), not m/s. Nothing safety-critical reads odometry — it feeds
diagnostics and stall detection only. Fixing these constants just makes the
reported pose correct.

**What changes when the drivetrain is final:** a velocity PID per wheel becomes
worth adding, `FOLLOW_DISTANCE_M` gains a real stopping-distance justification,
and `MAX_LINEAR_EFFORT` can be expressed as an actual speed limit. That is an
addition to `FollowController`, not a restructuring.

---

## 3. Motor driver board

**Assumed:** L298N-class wiring (`IN1`/`IN2` + `ENA` PWM), selected in
`main.cpp` by one constructor argument.

`MotorDriverHw` already implements all three plausible styles — `PwmEnable`,
`PwmPwm` (Cytron MDD3A, MX1508, DRV8833), `DirPwmStby` (TB6612FNG). Switching is
a one-line change plus pin assignments.

**Worth knowing for the power budget:** the L298N drops roughly 1.5 V across its
bridge. On a single 18650 through a buck/boost, that is a meaningful fraction of
your headroom. TB6612 or MX1508 are materially more efficient, and the TB6612's
`STBY` line gives a clean hardware motor-disable that pairs well with the
software E-stop.

---

## 4. Pin map

**Assumed** and documented in `include/pins.h`. Cheap to change — nothing
outside `src/hal/` reads it. Constraints already accounted for:

- GPIO 6–11 are wired to the SPI flash and unusable
- GPIO 34–39 are input-only with **no internal pullups** — fine for encoders
  *if* your encoder board has its own pullups, otherwise add 10 kΩ or move them
- GPIO 0, 2, 12, 15 are strapping pins; anything holding them at boot affects
  whether the ESP32 starts. The UWB chip selects are currently on 15 and 2,
  which is worth revisiting once the module is known.

**Level shifting:** the HC-SR04 echo pin outputs 5 V. The ESP32 is not 5 V
tolerant. Use a 1 k/2 k divider or a level shifter.

---

## 5. Things this build deliberately does not do

Recorded so they do not get quietly assumed later:

- **No mapping or SLAM.** Two ToF cones and one sonar cone, all forward-facing.
  There is no side or rear sensing and no memory of the room.
- **No path planning.** Avoidance is stop-then-nudge, and it gives up after four
  attempts rather than pretending it can find a way around.
- **No absolute heading.** The MPU6050 drifts a few degrees per minute and there
  is no magnetometer to correct it.
- **No ROS 2.** The ESP32 is the only compute. If ROS-style modularity is wanted
  later, the seam is `lib/control` — it consumes a `SensorSnapshot` and emits a
  `DriveCommand`, so micro-ROS or an added SBC would slot in at that boundary
  without touching the control logic.
