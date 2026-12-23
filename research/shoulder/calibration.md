# Can we predict a wave we did not calibrate on?

[Shoulder geometry](README.md) · [Bench plan](../roboparty/#one-shoulder-experiment) · [Mango comparison](../mango/)

A good average prediction can still miss a collision. In this synthetic example the typical tracking error measured by root mean square is 0.326°, yet the largest error reaches **2.296° at 0.44 seconds**. The generator deliberately added a short disturbance to the evaluation trace.

![Synthetic input passes the 22 mm head contact angle at 0.44 seconds while the model predicts no contact](fixtures/wave.svg)

| Stressed geometry | Predicted gap at peak | Gap from synthetic peak | First sample below 1 mm |
| --- | ---: | ---: | ---: |
| 22 mm edge, 18 mm overhang | 1.022 mm | −0.067 mm | 0.42 s |
| 23 mm edge, 18 mm overhang | 1.885 mm | 0.775 mm | 0.44 s |

The 23 mm edge avoids contact in this example but still misses the trial margin. Neither result establishes a physical joint limit. The model generates a prediction before the scoring step examines the rest of the evaluation angles.

## Replay

From the repository root with Python 3.10+ and no additional libraries, run

```sh
python research/shoulder/calibrate.py research/shoulder/fixtures/calibration.csv research/shoulder/fixtures/wave.csv
python -m unittest discover -s research/shoulder -v
```

The [fixture generator](fixtures/generate.py) sums delayed step responses and uses deterministic synthetic noise. Rebuild the figure with [plot.py](fixtures/plot.py). The tests also change every evaluation angle after the first and check that the prediction stays identical.

## How the estimator works

[calibrate.py](calibrate.py) is an independent Kibi implementation for one lateral joint. It uses elementary least squares and a first-order discrete response. It contains no RoboRAS code, data or dependencies. The [research notes](../roboparty/) give the background and upstream terms.

For each candidate delay, shift the requested angle by that many samples. Let u be the delayed demand, y the current output angle and s the sign of the last nonzero demand change. Retain the direction through holds. The starting demand extends backwards with direction zero.

```text
next angle = y + response × (u − y + zero offset + s × direction term)
```

The estimator groups the calibration increments by direction and subtracts group means to fit one shared response fraction. The two intercepts give the zero offset and signed direction term. It requires motion in both directions and a response fraction in (0, 1]. It selects the delay with the smallest free-running calibration error, searching zero to eight samples by default. Check the search boundary flag before interpreting a delay. The command at sample k affects the interval starting at k plus the delay.

The synthetic calibration injects a 30 ms delay, 0.35 response fraction, +0.60° offset and −0.25° direction term. The fit recovered 30 ms, 0.3501, +0.5997° and −0.2505°. The direction term approximates a reversal bias. It cannot isolate physical gearbox backlash from friction or sensor errors.

## Using future traces

Use two synchronized CSV files with the exact header `time_s,command_deg,observed_deg`. Start both clocks at zero, sample uniformly at the same rate, and use positive angles outward from arm down. Record independent output angles, preferably from a calibrated external reference. Keep commands, angle observations and timestamps on the same time base. Preserve the original raw data and any resampling procedure.

Use a varied bidirectional sequence for calibration. Keep an entirely separate gesture for evaluation. The program rejects identical command sequences, missing columns, nonfinite samples and inconsistent timing. These checks cannot establish independent collection or prove that an input file came from hardware. Capture fixture ID, load, sensor resolution, clock uncertainty and build revision separately.

The replay initializes with the first observed angle, then predicts from commands alone. The report compares subsequent samples without shifting them to hide lag. Peak clearance uses the fixed-head model at sampled angles only. An unsampled spike can still be missed. The model has no load, temperature, camera calibration, multi-axis coupling, uncertainty estimation or active control. A physical verdict remains unknown.
