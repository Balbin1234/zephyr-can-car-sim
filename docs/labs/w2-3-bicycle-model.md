# Lab 2.3: The kinematic bicycle model

You write one function, `stepVehicle()` in `sim/src/core/vehicle.cpp`. Everything
around it is already in place: the keyboard, the fixed-timestep loop and the
interpolated rendering. Until you write it, the car stands still.

## The big picture

```
 keyboard ─┐                                                    ┌─> renderer (now)
           ├─> VehicleCommand ─> stepVehicle() ─> VehicleState ─┤
 CAN (M3) ─┘   throttle, brake,   100 times/s     x, y, heading, └─> CAN status frames (M3)
               steer request                      speed, steer
```

- **`VehicleCommand`** is what the driver *asks for*. Today the keyboard
  fills it in once per frame (`platform/keyboard.cpp`). In M3 a Zephyr ECU
  sends the same three numbers over CAN, and nothing below this line changes.
- **`stepVehicle()`** is the physics. It is a pure function: it takes the
  old state and returns the new one. It has no clock, no globals and no
  SDL. The loop calls it every 10 ms of simulated time.
- **`VehicleState`** is what the car *actually does*. The renderer draws it,
  and later the ECUs read it back (speed, steering angle) as sensor values.

The gap between *asked for* and *actually does* is the point of the whole
project. An ECU sends a request, the actuator follows it with some lag and
some limits, and the ECU sees the result through sensors. Your model creates
that gap in two places: the steering can't turn instantly, and the speed
changes only through acceleration.

## The model

Picture the car as a bicycle: both rear wheels become one wheel on the
centre line, and so do both front wheels. The model is "kinematic" because
it assumes the tyres never slide: each wheel rolls exactly where it points.
That holds well at normal speeds. It stops holding when you take a corner at
a speed where a real car would skid.

The reference point is the centre of the rear axle. With wheelbase `L`, speed
`v`, heading `ψ` and front-wheel angle `δ`:

```
x' = v·cos ψ
y' = v·sin ψ
ψ' = v·tan δ / L
```

Two actuators sit in front of this:

- **Steering:** `δ` moves toward the requested angle at most `maxSteerRate`
  rad/s, and never goes past `±maxSteerAngle`.
- **Speed:** `a = throttle·maxAccel − brake·maxBrakeDecel − rollingDecel − dragCoeff·v²`,
  and `v` never goes below 0, because there's no reverse yet.

All parameters are in `VehicleParams` (`core/vehicle.hpp`).

## Your task

Implement `stepVehicle(state, command, params, dt)`. One way to split it up:

1. **Steering actuator.** Clamp the request to full lock, then move the
   actual angle toward it by at most `maxSteerRate·dt`.
2. **Speed.** Compute `a`, update `v`, and clamp it at 0.
3. **Pose.** Advance `heading`, then `x` and `y`, using the *new* speed.
   Updating speed first and position second is called semi-implicit Euler.
   Don't wrap the heading into ±π: the renderer interpolates it with a plain
   lerp, and a jump from π to −π would make the car spin round once.
4. Return the new state, and leave the input untouched.

`<algorithm>` (`std::clamp`, `std::max`) and `<cmath>` are all you need.

## Check it

```bash
scripts/test.sh      # builds, then runs sim/tests/vehicle_test.cpp
scripts/run.sh       # then drive it
```

The test prints one line per check with the measured value, so a failure
tells you what went wrong. While `stepVehicle` is still the stub, only
"no input, no motion" and "same inputs, same result" pass.

When the tests pass, drive it:

- Hold Up: the car pulls away and tops out near 176 km/h. (The HUD comes in
  step 5; until then, you'll see it in how fast the grid scrolls.)
- Tap Left: the front wheels turn over about half a second, not instantly.
- Full lock at walking pace: a circle about 8.5 m across. At speed, the
  keyboard asks for less lock (see `steerLimit()` in `keyboard.cpp`), as a
  driver would.

## Questions

<details>
<summary>Why the rear axle as the reference point?</summary>

The rear wheels don't steer, so the rear axle always moves exactly along the
heading. That's what makes `x' = v·cos ψ` true with no side-slip term. Any
other point (the centre of mass, say) also moves a little sideways in a turn,
and the equations need an extra angle `β`.
</details>

<details>
<summary>Where does the turning radius R = L / tan δ come from?</summary>

When the wheels don't slide, each wheel's axle line points at the turn
centre. The rear axle line and the front axle line (turned by `δ`) meet at a
point `R = L / tan δ` beside the rear axle. At full lock that's
2.6 / tan 0.55 ≈ 4.24 m, which is what the circle test checks. You also get
it from the equations: `R = v / ψ'`.
</details>

<details>
<summary>Why does the model get worse at high speed?</summary>

It assumes the tyres can supply any sideways force a turn needs. Lateral
acceleration is `v² / R`, so at 30 m/s on full lock it would be over 200
m/s², about 20 g. Real tyres give up around 1 g and the car slides. A
*dynamic* bicycle model adds tyre forces and slip angles to capture that.
Here, the keyboard caps the steering so lateral acceleration stays under
8 m/s² instead.
</details>

<details>
<summary>Why update speed before position?</summary>

Plain (explicit) Euler uses only the old state everywhere. Using the new
speed for the position update costs nothing and is a bit more accurate, and
for oscillating systems it's much more stable. The bigger point is that with
a fixed `dt` and no clock, the result is reproducible to the last bit, which
the determinism test checks.
</details>

<details>
<summary>Which of these will an ECU control in M3?</summary>

Exactly the three `VehicleCommand` fields. A steering ECU might run a
controller that turns "follow the centre line" into `steerAngle` requests,
reading back `VehicleState::steerAngle` and `heading`. The rate limit you
just wrote is the actuator it has to cope with.
</details>
