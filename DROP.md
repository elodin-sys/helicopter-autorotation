# How late does the light rotor turn around?

The guided rotor in [Slaymaker and Gray, NACA TN 2870](https://ntrs.nasa.gov/citations/19930083724)
isolates two quantities the free-flight experiment cannot separate easily. Ballast changes the
mass the rotor has to arrest. Shaft inertia changes the energy available at a given speed.

```sh
python drop.py
elodin editor build/drop/db --read-only --schematic drop.kdl --offline --replay --addr 127.0.0.1:32642
```

On Windows, `Open-Elodin.cmd drop` opens the same recording. Use a fresh output
directory for each run. To compare another run, pass `--out build/second` to the
script and use `build/second/db` in the Editor command.

On each velocity plot the white line connects manual readings of the dashed experimental
trace. Amber uses the flight model's fixed thrust coefficient limit. Teal holds the limit
on thrust coefficient divided by solidity fixed. Positive speed points down. Watch the
zero crossing and then compare the time and depth of the minimum. In the lower panels,
the shaft reads white for measured and amber for modeled. The pitch histories are inputs,
amber for the heavy rig and teal for the light one.

## What the comparison shows

| Loading (lbf/ft²) | Inertia (slug ft²) | Ramp (s) | End of comparison (s) | Measured minimum (m/s) | Fixed limit minimum (m/s) | Speed RMSE (m/s) |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.295 | 1.25 | 0.26 | 1.6 | −1.35 | −0.33 | 1.02 |
| 0.855 | 1.25 | 0.25 | 2.0 | 0.67 | 2.37 | 1.06 |
| 0.491 | 0.66 | 0.20 | 1.0 | 2.00 | 2.14 | 0.78 |
| 0.246, flagged | 0.66 | 0.23 | 1.0 | −0.88 | −1.83 | 0.66 |

These minima cover only the time windows shown. The light rotor is still climbing faster
at the last reading. Its measured reversal occurs near 0.864 s. The model reverses at
1.306 s and predicts 2.00 m net downward travel at 1.6 s, versus 0.50 m from the
readings. In the heavy case the model reaches minimum sink at 1.66 s, ahead of the
1.8 s sample with the lowest observed speed. It retains about 112 rpm too much
at 2 s. The shaft speed RMSE is 78 rpm over the five comparison points.

The lower inertia case at 0.491 was held out. Its minimum looks close, but comes
about 0.4 s late. The authors question the 0.246 case on printed pp. 9–10.
It stays visible as flagged evidence and is excluded from any assessment of transfer.

## What drives the error

The fixed coefficient cap of 0.0055 is active for about 99% of the light and heavy
trajectories. Reversing the curvature of the pitch ramp changes final sink by only
0.13 and 0.15 m/s respectively. The blade loading experiment scales the cap by
0.0796 divided by the MIT rotor solidity, with no fitting to the drops.
That scaling makes the heavy assembly reverse at 0.59 s, even though it stayed
in descent in the experiment. The heavy velocity RMSE rises from 1.06 to 3.37 m/s,
and the lower inertia holdout RMSE rises from 0.78 to 2.86 m/s. Simply raising the
limit cannot explain the measured motion. The next check should compare thrust
and torque at matched blade pitch and speed through the low-speed regime.

The model integrates vertical speed, distance, shaft rotation rate and induced air
velocity. It calls the flight model's `disk` function with no forward velocity and
the bench geometry. Gravity is 9.80665 m/s². There is no engine, tail, guide friction,
body drag or ground force in this calculation. The initial induced velocity
balances weight at zero pitch. The shaft torque and wake acceleration are unconstrained
at release, so an imperfect initial steady state can contribute to the discrepancy.
A forward-flight momentum approximation is especially uncertain during axial
descent. Its errors here cannot be assigned to the limit alone.

The rig has two blades, radius 4 ft and solidity 0.0796. Inertia is converted with
1 slug ft² = 1.355817948 kg m². Total mass follows from loading times disk area.
Assumed density is 1.225 kg/m³, lift slope is 5.75 per radian, profile drag coefficient
is 0.010 (representative of Figure 9), and the momentum factor is 1.
The paper describes a parabolic pitch history and provides total duration. The
individual flash times for each run are unavailable here. The reconstruction uses
12.5° times `2f − f²`, with `f` the fraction of the ramp completed. The sensitivity
run uses `f²`. Neither curve is a measured pitch record.

## Audit the readings

The [scan](https://ntrs.nasa.gov/api/citations/19930083724/downloads/19930083724.pdf)
has SHA-256 `61051a2a56af9c1602d99be4002f621cb558752b56b56cd141eae19c28575c10`.
Render the indicated PDF pages using `pdftoppm -scale-to N -f PAGE -singlefile -png paper.pdf plot`.
Coordinates start at the top left. The exact picks and units are in [drop.py](drop.py).

- Figure 19, page 35, N = 3060. The [issue primer](https://github.com/elodin-sys/elodin/issues/1113)
  gives picks relative to (400, 1050). Start near local x = 15, step 122 px per 0.2 s.
  Zero speed is at y = 742, with 60.75 px per ft/s.
- Figure 20, page 36, N = 1500. Our picks start near x = 270 and advance roughly 72 px
  per 0.2 s. Zero is near y = 964, with 36.2 px per ft/s. The grid is slightly skewed.
- Figure 15, page 31, N = 1840. Initial speeds are approximate. The light and 0.491
  runs use the nearest durations available in Figure 15 (0.22 and 0.21 s).
  For the heavy run use the upper solid trace every 0.4 s from x = 306 to 675.
  The 0 and 800 rpm gridlines are at y = 773 and 186. The solid lines in Figures 19
  and 20 represent the paper's theory and are excluded.

`build/drop` contains full model traces and pointwise error tables. Speed RMSE
excludes the imposed initial sample. The reading band adds 0.15 m/s for manual picks
to 4% of measured speed. It is a sensitivity guide, with no confidence level attached.
The paper also quotes about 2% rotor speed uncertainty, 5 ms timing precision and
a quarter degree of pitch uncertainty. Upward impulse is inferred from the change
in velocity plus gravity over the observation interval. It includes every external
non-gravitational force on the assembly. Only the simulated rig attributes it all to thrust.
