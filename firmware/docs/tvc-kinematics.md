# Monoprop TVC linkage validation

The current **independent planar linkage model** is consistent with the supplied
dimensioned drawing. This validates the software geometry, not the assembled
mechanism's measured angle, servo direction, or combined-axis motion.

## Polar envelope and circular sweep

Production angle commands now satisfy `sqrt(X² + Y²) <= 15 degrees`, centered
on the saved mechanical zero. Outside requests are scaled radially, preserving
their azimuth: `(15,15)` becomes approximately `(10.607,10.607)`. This shared
flight-core limit applies to command clamping, Ready/Armed jog, flight actuator
conditioning, and the Teensy linkage conversion. Slew limits also bound the vector
length of an update rather than each component separately. The raw-pulse zero
calibration tool still has electrical pulse limits: it is not a flight-angle API.

`tvc-smoke` sweeps X then Y, with the inactive axis at calibrated zero, and then
traces one full circle at the limit: `X=15*cos(phase)`, `Y=15*sin(phase)`. The
circle takes 10 seconds with 20 ms updates. It ramps from center to `(15,0)`,
traces all four quadrants, ramps back to center, and repeats the whole sequence.
Trims are applied after limiting/kinematics, so the circle is about the saved
1466/1450 us neutral. The two PWM waveforms need not be circular because their
linkages have different gains.

This is a circular boundary in the two angle-command coordinates. It does not
establish an exact physical 3D cone or tip circle for a coupled nested gimbal;
that still requires measured cross-axis validation, rotation order and attachment
coordinates. PWM quantization, backlash and imperfect calibration also remain.

## Inputs and calibrated zero

| Firmware channel | Pin | Horn radius h | Gimbal radius r | Rod length L | Zero pulse p0 |
| --- | --- | --- | --- | --- | --- |
| X / bottom | 8 | 55.2 mm | 42.8 mm | 55.8 mm | 1466 us |
| Y / top | 7 | 43.1 mm | 42.8 mm | 73.1 mm | 1450 us |

Zero pulses are 1500 us plus the saved trims (-34, -50 us). These are the current
calibration values; regenerate the report if configuration changes.

Hitec's [D625MW specification](https://www.hiteccs.com/public/uploads/data_sheet/HCS_D625MW_Specsheetv2.2_102-1729815476.pdf)
lists default travel +/-60 degrees over 900..2100 us, centered at 1500 us. The
owner confirmed factory programming is unchanged. Thus the nominal gain is
**10 us per horn degree**. The same sheet lists 2 us deadband and maximum 0.5
degree gear-train backlash. Do not mistake a computed angle for that level of
physical accuracy: those correspond near zero to about 0.26/0.20 degrees of X/Y
TVC deadband and 0.65/0.50 degrees of X/Y TVC backlash, respectively. These are
nominal geometric equivalents, not measurements or an error budget.

## Geometry and conversion

For each section independently, take a local horizontal coordinate pointing along
the neutral horn/gimbal arm and a vertical coordinate pointing down the rod.
Let the gimbal pivot be O=(0,0). For parallel horizontal arms and a vertical rod
at the calibrated zero, the servo shaft is S=(r-h,-L). Positive angles turn the
arms toward local down. This local sign is not automatically a flight body-axis sign.

For gimbal tilt theta and horn rotation alpha **relative to calibrated zero**:

```text
gimbal ball joint: G = (r*cos(theta), r*sin(theta))
servo ball joint:  H = (r-h+h*cos(alpha), -L+h*sin(alpha))
constraint:       |G-H|² = L²

dx = r*cos(theta) - (r-h)
dy = r*sin(theta) + L
d  = sqrt(dx² + dy²)
alpha = atan2(dy,dx) - acos((h²+d²-L²)/(2*h*d))

pulse_us = p0 + direction * 10 * alpha_degrees
```

This selects the continuous assembly branch through alpha=theta=0; the driver
also clamps requested tilt, horn travel and pulse width. Both direction flags
are currently uninverted. The same mapping is exposed as
`TvcServoConfig::gimbal_deg_to_pulses` and used by the actual PWM driver, so the
host report does not carry a separate copy of the flight conversion.

Near zero, in degrees and microseconds:

```text
theta_X ≈ direction_X * 0.128972 * (pulse_X - 1466)
theta_Y ≈ direction_Y * 0.100701 * (pulse_Y - 1450)

pulse_X ≈ 1466 + direction_X * 7.753623 * theta_X
pulse_Y ≈ 1450 + direction_Y * 9.930394 * theta_Y
```

Use the finite-rod solver for the full range, rather than a single linear factor.
For example, nominal +15 degree commands produce 1582 us (X) and 1599 us (Y).

**Trim is an electrical offset, not a measured geometric horn angle.** Do not
insert -3.4 or -5 degrees into the CAD linkage just because the zero pulses differ
from 1500 us. Spline clocking and mounting also affect the physical horn direction.
Treating the trimmed position as the diagram's horizontal position is a useful
initial approximation. If the horns are noticeably inclined at TVC zero, we need
their measured neutral inclination and shaft/ball-joint coordinates to update
the model. A zero adjustment alone cannot identify that geometry or servo gain.

## Numerical checks

The host test independently reconstructs the rigid rod and solves its forward
geometry with f64 trigonometry and bisection. It checks the actual firmware f32
inverse solver at 3001 points per axis, from -15 to +15 degrees in 0.01 degree steps.
With the current configuration:

- Maximum reconstructed tilt error before pulse rounding: **0.003511 degrees**.
- Maximum reconstructed tilt error after integer-us rounding: **0.067793 degrees**.

These exclude PWM timer quantization, servo deadband, backlash, compliance,
measurement error, unknown neutral inclination, and cross-axis coupling.
Additional tests cover fixed rod length, monotonicity, direction inversion about
the trimmed zero, and pulse clipping. These are analytical/software checks only.

```bash
cargo test -q --offline -p monoprop-teensy41-firmware --lib tvc_ -- --nocapture
cargo run -q --offline -p monoprop-teensy41-firmware --example tvc-kinematics
```

The host-only example prints CSV using the actual configuration and actuator
math. It never opens a serial port or moves hardware. The paired X/Y columns
describe two independent one-axis predictions, not validation of simultaneous tilt.

## Physical validation without overwriting zero calibration

Keep motor/ESC power disconnected and the linkage clear. Attach the Teensy to
WSL, close other serial monitors, and run the existing flashed tuning firmware:

```bash
~/.local/share/pipx/venvs/platformio/bin/python tools/tvc_tune.py --port /dev/ttyACM1 --no-save
```

This new host option disables both automatic saving and the `save` command. The
existing firmware already supports these pulse commands; no flash is needed.
Use the currently enumerated serial port if it changes.

Measure the gimbal/thrust-axis angle relative to the fixed frame, not the servo
horn angle. Hold the other axis at its calibrated zero. Start with +/-1 degree,
then +/-2 degrees; inspect for binding before trying larger angles. The following
commands are **absolute trims relative to 1500 us**, as required by the terminal:

| Target local TVC tilt | X test command (Y stays -50) | X pulse | Y test command (X stays -34) | Y pulse |
| --- | --- | --- | --- | --- |
| -5 deg | `-73 -50` | 1427 us | `-34 -100` | 1400 us |
| -2 deg | `-50 -50` | 1450 us | `-34 -70` | 1430 us |
| -1 deg | `-42 -50` | 1458 us | `-34 -60` | 1440 us |
| 0 deg | `-34 -50` | 1466 us | `-34 -50` | 1450 us |
| +1 deg | `-26 -50` | 1474 us | `-34 -40` | 1460 us |
| +2 deg | `-18 -50` | 1482 us | `-34 -30` | 1470 us |
| +5 deg | `5 -50` | 1505 us | `-34 0` | 1500 us |

Record target angle, measured angle in both tilt directions, pulse width and
approach direction. Repeat each point from increasing and decreasing pulses to
distinguish scale error from backlash. Return to **`-34 -50`** before `quit`;
closing the terminal holds the last command rather than returning to zero.
Do not use ordinary auto-saving trim mode for this check.

The screenshot labels the bottom section's rotation about CAD Z and the top
section's rotation about CAD X, with CAD Y vertical. The flight state uses body
**+Z as its thrust axis**. Firmware X/Y are channel names, not proof of that
coordinate transform. Confirm which positive physical tilt each channel produces
before changing `TVC_X_INVERTED`/`TVC_Y_INVERTED` or body-axis mapping. The drawing
alone cannot resolve the complete installed body-frame transform.

Finally check small combined demands, such as (+2,+2), (+2,-2), (-2,+2), (-2,-2),
and measure both angles. The current solver treats the two rods independently;
the section views alone do not validate three-dimensional nested-gimbal coupling.
If residual errors depend on the other axis, full 3D pivot/attachment coordinates
and gimbal rotation order are needed, rather than another zero trim.

The existing Lander `vehicle/tvc.rs` provides angle/slew behavior, not this
Monoprop mechanical linkage. Preserve its physical-angle interface and perform
this vehicle-specific pulse conversion once, in the Teensy actuator driver.
