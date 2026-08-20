# Self-following cart — firmware

ESP32 firmware for a small indoor cart that follows one person wearing a UWB tag
while stopping for obstacles. v3 tabletop prototype: proof of concept, not a
product.

## Layout

```
include/pins.h        every pin assignment, one file
include/config.h      every threshold, gain and timing
lib/interfaces/       pure virtual driver interfaces — the swap points
lib/control/          decision-making. no Arduino.h. compiles on a laptop.
src/hal/              the only code that touches pins, I2C or SPI
src/main.cpp          composition root + scheduler. no behaviour.
test/test_control/    unit tests + simulation harness, no hardware needed
docs/                 open hardware decisions and what they cost
```

The split that matters: **`lib/control` cannot see hardware and `src/hal` cannot
make decisions.** Control logic takes a `SensorSnapshot` and returns wheel
efforts, so every behaviour — following, avoiding, stopping, giving up — is
testable in milliseconds without flashing anything.

## Running the tests

```bash
pio test -e native
```

36 tests, no hardware required. They cover the E-stop, safety gate, distance
hold, tag acquisition and loss, obstacle avoidance, and the UWB bearing maths.

## Building and flashing

```bash
pio run -e esp32dev -t upload
```

Then open the serial monitor at 115200 and type `help`.

## Bringing it up, in order

The build order is deliberate: each stage is verifiable before the next one
exists, and the safety layer comes before the parts that can move the cart.

**a. Drivetrain, over USB, nothing else wired.** Flash, then:

```
drive 0.3 0
```

Check both wheels turn forward. If one runs backwards, set `inverted = true` for
that side in `main.cpp` rather than swapping wires. `status` shows encoder
counts — they should climb, and `[STALL?]` appears if you command motion and get
no ticks.

**b. E-stop.** `stop` latches; nothing moves afterwards, including `drive`.
`resume` returns to IDLE — never straight back to following. Holding the
physical button for 1.5 s also clears it, so the cart can be reset without a
laptop. Verify the panel cutoff switch separately: it is in the motor power path
and works whether or not the firmware is running, which is the whole point.

**c. Obstacle sensors.** `sensors` prints raw values with ages. Both VL53L0X
share address 0x29 at power-up and are reassigned during boot — if one reads
`invalid`, check its XSHUT pin first.

**d. UWB.** Not implemented against real silicon yet, on purpose — see
`docs/HARDWARE_UNKNOWNS.md`. Meanwhile the whole follow loop runs on injected
ranges:

```
follow
uwb 2.0 2.0      # tag 2m ahead, centred — cart drives forward
uwb 1.9 2.1      # tag off to the left — cart turns
uwb 0.8 0.8      # at the target distance — cart holds
uwbdrop          # tag lost — cart stops, then gives up to IDLE
```

**e. IMU.** Keep the cart still for the first 1.5 s after boot; gyro bias is
measured then and any motion during it is baked in permanently.

**f. Full loop.** `telem` gives 5 Hz telemetry: state, command, wheels, ranges,
and which safety reasons are active.

## Safety model

Four layers, in order of trustworthiness:

1. **Panel cutoff switch** in the motor power circuit. Not visible to firmware,
   works if the ESP32 has crashed.
2. **Motor driver latch.** `emergencyStop()` puts the driver in standby and
   requires an explicit resume — so a controller bug cannot deliver motion.
3. **`SafetyGate`.** Every command passes through it; it can only reduce motion,
   never create or redirect it. Stale sensors, a missed loop deadline, or a
   range below threshold all zero the output, and safety stops bypass the slew
   ramp so they take effect on the same tick.
4. **State machine.** `STOPPED` is reachable from everywhere and leaves only by
   deliberate operator action.

Layers 2–4 are independent: each one alone stops the cart. That is the point.

## Known limitations

Two forward-facing ToF cones and one sonar cone is the entire picture of the
world — no side or rear sensing, no memory, no map. Dark, angled, or soft
surfaces are invisible to the ToF sensors. Avoidance is reactive and gives up
after four attempts. UWB bearing from a 16 cm baseline is coarse enough that the
control loop treats it as left/centre/right rather than an angle.

The firmware is built to fail toward stopping. When it does not know, it stops.
