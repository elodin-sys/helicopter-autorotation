# Helicopter autorotation

A helicopter descending at 5 m/s travels a metre in the 200 milliseconds it takes a delayed height reading to arrive. Can the controller still time its flare, the braking maneuver before landing?

This example for [Elodin #1113](https://github.com/elodin-sys/elodin/issues/1113) flies the same simulated power loss three ways. Compare the flare with current height, a delayed reading, and a delayed reading updated using vertical speed. Python runs the longitudinal model and writes telemetry for the native Elodin Editor. The model stops at first skid contact. It is intended for simulation experiments only.

## Run the example

Use Python 3.12 and [Elodin 0.23.0](https://github.com/elodin-sys/elodin/releases/tag/v0.23.0). From the repository root, create a virtual environment and install the two Python dependencies.

```sh
python -m venv .venv
# Activate with source .venv/bin/activate or .\.venv\Scripts\Activate.ps1 in PowerShell
python -m pip install -r requirements.txt
python experiment.py --offline
elodin editor build/run/comparison/db --read-only --schematic compare.kdl --offline --replay --addr 127.0.0.1:32642
```

On Windows, you can also run **Open-Elodin.cmd** after generating the recordings. Put the official portable elodin.exe beside the launcher, set ELODIN_EXE to its full path, or install it on PATH. Each experiment requires a fresh output folder. The [reference check](#reproduce-the-comparison-and-tests) uses a separate directory.

## Watch the flare

The three aircraft share one time axis. Their lanes are offset visually by 1.9 m to either side. The clocks, longitudinal positions and altitudes come directly from the simulations. The comparison stops on the last shared millisecond at or before the first contact. Use a single-flight replay to see the others reach the ground. The landing mark is fixed at 46 m. The orange and white poles are 9 m tall and the runway ticks are 5 m apart.

| Aircraft | Height input | Flare command | Height then | Downward skid speed at contact | Pitch at contact |
| --- | --- | ---: | ---: | ---: | ---: |
| Gold | Current | 4.45 s | 8.92 m | 1.36 m/s | 1.40° |
| Orange | 200 ms old | 4.65 s | 7.88 m | 1.64 m/s | 8.44° |
| Teal | 200 ms old, updated with measured descent speed | 4.45 s | 8.92 m | 1.36 m/s | 1.40° |

1. At 0.50 s the engine disconnects. The rotor continues turning. Look at the shaft speed in a single-flight view.
2. Slow the replay near 4.43 s. All three aircraft cross 9 m together. At 4.45 s the delayed sensor still reads 9.95 m. The teal controller integrates recent vertical speed over the age of the reading. It estimates 8.92 m and starts braking.
3. At 4.65 s the orange controller finally switches. Compare pitch and sink rate through first contact. More remaining RPM can coexist with a harder descent.

To inspect individual runs, use `Open-Elodin.cmd nominal` or substitute `height_delay`, `height_predicted`, `missed_raw` or `missed_guard`. With a different platform, change the database folder and keep the single-flight layout.

```sh
elodin editor build/run/missed_raw/db --read-only --schematic landing.kdl --offline --replay --addr 127.0.0.1:32642
```

The cyan vector shows rotor thrust. The amber vector shows velocity. The arrow scales differ. The recorded blade angles follow integrated shaft phase. Apparent spin can reverse at normal screen refresh rates, especially on the geared tail. Inspect at reduced speed. Close one replay before launching the next on the same ports. Always use `--read-only` with these compact databases.

The comparison gives the aircraft the full height of the left pane. Select the **Pitch** tab next to **Flare command** to follow the attitude change. In a single flight, the three groups on the right switch between pickup speed, age and rotor energy, actuator motion, induced speed and thrust, and the descent measurements.

**Replay checks.** The original comparison ran in Elodin 0.23.0 on Windows. The revised layouts are checked with the Elodin command-line parser. After generating both the offline run and the guided drops, `python verify_replays.py` checks graph channels and meshes, shared timestamps, poses and comparison camera geometry. It projects bounding boxes for each body and both rotors at each recorded time for a 1.2 wide-to-high viewport. These checks cannot detect occlusion, clipped text or GPU rendering problems.

## What changed across 24 paired descents

The same 24 starting conditions were flown twice, once with a delayed reading and once with the age correction. The initial check requires downward skid speed below 1.5 m/s, absolute horizontal skid speed below 1 m/s and absolute pitch below 5° at first contact. Roll is outside this planar model.

| Measure | Delayed | Corrected |
| --- | ---: | ---: |
| Cases meeting all three targets | 8/24 | 15/24 |
| Median downward skid speed | 1.62 m/s | 1.43 m/s |
| Median absolute pitch | 8.30° | 1.71° |
| Median minimum shaft speed | 941 rpm | 831 rpm |

Seven cases gained a pass and none lost one. All nine remaining misses exceeded the downward-speed target. Five pairs had higher contact sink speed with correction. Every corrected flight reached the assumed thrust cap and spent some time in uncertain inflow conditions. The speed measurements are ideal and the height timestamps are known. This small development set cannot quantify operational reliability.

**A separate pulse experiment.** Both pickups miss the first shaft edge after 5.72 s. A reciprocal-period estimator sees roughly half speed for one interval. A second estimator provisionally infers a missed turn and revises that decision on another long interval. The raw and guarded cases reach contact at 1.43 and 1.36 m/s downward, respectively. Both meet the three targets. The synthetic pulse test also includes a real sustained slowdown, indistinguishable from the dropout at the first long interval. It does not test an actual mechanical rotor fault.

## What if the wake takes time to respond?

A blade pitch change alters thrust before the flow through the rotor reaches a new equilibrium. The original cases solve for equilibrium on every step. The `wake_` cases carry the induced speed as a state. They start in the same powered trim and receive the same controller settings.

```sh
elodin editor build/run/wake_comparison/db --read-only --schematic compare.kdl --offline --replay --addr 127.0.0.1:32642
```

On Windows use `Open-Elodin.cmd wake`. To inspect a single aircraft, select `wake_nominal`, `wake_delay` or `wake_predicted`. Compare induced speed, shaft speed and collective through the flare. In the delayed case the controller brakes later. The delayed run retains a higher minimum rotor speed but reaches the ground with greater sink and pitch.

| Wake model | Height input | Downward skid speed | Pitch at first support | Minimum rotor speed |
| --- | --- | ---: | ---: | ---: |
| Steady | Delayed | 1.64 m/s | 8.44° | 957 rpm |
| Steady | Corrected | 1.36 m/s | 1.40° | 826 rpm |
| Dynamic | Delayed | 1.61 m/s | 7.39° | 953 rpm |
| Dynamic | Corrected | 1.37 m/s | 1.26° | 826 rpm |

The apparent air mass follows [NASA TM 88327, section 2](https://ntrs.nasa.gov/api/citations/19870015049/downloads/19870015049.pdf#page=9). It is 0.637 times the mass of air in a sphere with the rotor radius. The model divides blade thrust minus wake momentum flux by that mass to obtain the induced acceleration. Our extension uses the existing forward-flow magnitude and wake factor in that flux. The hover approximation alone offers no validation in recirculating descent. The code integrates rotor, wake and airframe together, then checks the air impulse independently by trapezoidal quadrature. Halving the dynamic step changes nominal downward skid speed by less than 0.001 m/s.

### New starting conditions and an imperfect speed measurement

The next 24 seeds, 111324 through 111347, were reserved for a second comparison. They use the same distributions as the development set and the dynamic wake. The second pass adds independent zero-mean Gaussian errors of 0.15 m/s standard deviation at 20 Hz. This is a sensitivity assumption. Both controllers see the same sequence of errors for each seed. The code keeps the 1 kHz physical speed separate from the held sample.

```sh
python campaign.py --out build/wake.csv --first 111324 --dynamic
python campaign.py --out build/noisy.csv --first 111324 --dynamic --noise 0.15
```

| Speed input | Delayed passes | Corrected passes | Gained | Lost | Both pass | Both miss |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Ideal | 12 | 13 | 3 | 2 | 10 | 9 |
| Noisy | 11 | 14 | 4 | 1 | 10 | 9 |

Correction helped four noisy cases and hurt one. The single-case result overstates how consistently the correction helps. The two rows reuse starting conditions and the paired counts are small. They cannot establish that adding noise helps. The earlier 8 to 15 result also uses different seeds and a different wake model, so its change cannot be attributed to the wake alone.

### Can the same model explain a vertical drop?

Run `python drop.py` and follow the [guided drop comparison](DROP.md). The simulated light assembly reverses 0.44 s late. The heavier one keeps descending, but misses the observed minimum by 1.70 m/s. Scaling the thrust limit to preserve blade loading makes it reverse incorrectly.

## Reproduce the comparison and tests

The full experiment downloads the Stanford paper and checks its SHA-256 digest before extracting Figure 3. It also creates the same replays as the offline run. Run this before the tests to include the paper regression.

```sh
python experiment.py --out build/reference
python campaign.py --out build/paired.csv
python -m unittest -v
```

The figure test skips when the PDF is absent. `campaign.py` uses seeds 111300–111323 with independent draws per seed. It varies shaft inertia from 0.072 to 0.088 kg m², start altitude from 25 to 31 m, speed from 7.5 to 8.5 m/s, wind after release from −1.25 to 1.25 m/s, and height delay from 100 to 250 ms. Positive wind is a tailwind. The controller is unchanged between trials except for enabling the correction.

| Artifact under `build/reference` unless noted | What to inspect |
| --- | --- |
| summary.json | Each parameter set, timing, energy residual, minimum RPM and duration near model limits |
| `build/paired.csv` | Every input, outcome and paired failure |
| nominal/flight.csv | 1 kHz telemetry plus the fractional time of first support |
| reference.json and figure3.csv | Paper hash, path counts and per-channel reference envelopes at 20 Hz |
| comparison.csv | Nominal model versus Stanford flight and simulation curves, aligned at each flare |
| comparison/db | Three-aircraft replay with native assets |
| wake_comparison/db | Same comparison with a dynamic inflow state |
| wake_nominal/db, wake_delay/db and wake_predicted/db | Individual dynamic inflow runs to first support |
| `build/drop/db` | Guided drops, published readings and thrust-limit sensitivity |
| missed_raw/db and missed_guard/db | Paired rotor pulse experiment |

## Model and limits

The flight article is a synthetic 5.1 kg helicopter with 0.75 m rotor radius and assumed freewheel inertia of 0.080 kg m². See `LAB` in rotor.py and the full configuration in summary.json. All tests start in powered trim. The engine stops supplying torque when the clutch releases. The main rotor retains its speed and the disconnected engine energy is accounted for separately. The tail remains geared to the main rotor. The pitch actuator, blade load, drag, inflow, fuselage pitch, shaft speed and position advance together with fourth-order Runge–Kutta at 1 kHz. Control updates at 20 Hz. The controller uses sampled inputs, and the standby guidance is initialized at the powered trim setting. It receives a scheduled power-loss signal. It has no reference-curve inputs.

The simulated state uses forward speed, positive downward sink and positive nose-up pitch. Main shaft torque is positive when the rotor consumes power. The induced speed and thrust coefficient are solved together from delivered blade pitch. A negative aerodynamic torque can accelerate the shaft without engine work. The energy check includes gravity, translation, pitch, shaft motion, disconnected engine energy, drag, wind, wake, profile and tail losses, and the work of the applied pitching moment. It tests the equations' internal consistency. It cannot validate the aerodynamic assumptions.

`rotor.bench()` independently reproduces the [issue primer](https://github.com/elodin-sys/elodin/issues/1113) calculation for the 8.2 kg MIT X-Cell 60 SE. It fixes lift to weight only for this inverse check. At 12 m/s in-plane speed, 167 rad/s and a separate 0.25 N m load, shaft acceleration changes sign at 10.8597 m/s descent. The flight loop solves thrust from blade pitch instead. The MIT power-loss case ends intentionally after three seconds, before landing. Its timeout is a partial trajectory. The MIT case and the laboratory surrogate have different geometry and inertia.

Three sensitivities matter before extending the example.

- Halving the step to 0.5 ms while preserving instrument clocks changes contact speed by less than 0.001 m/s. The alternative 2.5-weight thrust limit changes downward skid speed from 1.36 to 1.14 m/s. The aerodynamic limit matters much more than the integrator step here.
- The nominal trajectory spends 2.37 s in a region flagged for uncertain inflow and 0.23 s at the coefficient cap. The low-speed descent guard is a diagnostic. The [guided drops](DROP.md) expose large residuals in axial descent. Recirculating flow remains unvalidated. The changed-inertia and headwind case misses the speed target at 1.58 m/s.
- The planar model omits roll, yaw, blade flexibility, ground effect and impact dynamics. It ends at the first geometric skid crossing. The tail uses a simplified power balance. The current phase does not include hardware testing, full six-axis dynamics, an Elodin SDK flight loop or a real-world controller.

## Published evidence

[Abbeel, Coates, Hunter and Ng, ISER 2008, Figure 3](https://ai.stanford.edu/~pabbeel/pubs/AbbeelCoatesHunterNg_aaoarch_iser2008.pdf#page=8) supplies separate flight and closed-loop simulation panels. The paper reports 25 landings. Its artwork contains 26 flight paths and 20 simulated paths per channel. Record the counts separately. Trial identity is unknown. Each axis is calibrated independently, missing intervals are left blank and no channel medians are assembled into an aircraft state. Section 4.3 supports the provisional interpretation of forward velocity in m/s.

The median plotted crossing of 9 m precedes the marked flare by 132 ms in flight and 71 ms in Stanford's simulation. At two seconds past flare onset the median altitude gap is 0.726 m. Using each path's own 9 m crossing as the origin leaves a 0.548 m gap. This is an alignment sensitivity. The plot alone cannot identify a sensor delay.

Against those flight medians, the laboratory model's root mean square differences over 77 points from −1.0 to +2.8 s are 169 rpm, 0.84 m height, 2.59 m/s forward speed and 9.91° pitch. Its flare decelerates forward motion too quickly. These are descriptive differences for a separate airframe. The controller was tuned locally on synthetic descents. It was never fitted to the reference paths.

[Gavrilets, Mettler and Feron, Table 1 and equations 3–7, 11–12 and 28](https://users.encs.concordia.ca/~bwgordon/mit_heli_report.pdf) inform the rotor model and the separate MIT bench. Assumptions are isolated in rotor.py. The [NACA TN 2870 comparison](DROP.md) keeps the tower apparatus, input assumptions and measurement errors separate from the free-flight experiment.

## Licensing

Original code and generated geometry are offered under MIT or Apache-2.0 at your option. See LICENSE-MIT and LICENSE-APACHE. The referenced papers, Elodin software, and third-party data retain their own terms. Generate the reference statistics locally with reference.py. The repository excludes the paper, derived tables, replay databases and Editor binaries.
