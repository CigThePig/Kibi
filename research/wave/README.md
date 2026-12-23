# Turning head and moving shoulder

[Project](../../README.md) · [Run on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/wave.yml) · [Trial inputs](study.json) · [Shoulder calibration](../shoulder/calibration.md) · [Mango experiment](../mango/)

**Carry the 25 mm edge and delayed head turn into the next assembly study.** At the same 26° turn angle, starting the head motion later buys more space than adding a millimetre under the chin. The 24 mm edge clears one delayed gesture but loses its 1 mm target when the turn starts 100 ms earlier.

## Default replay

The columns give the *time of peak head rotation*, measured from the start of the wave. The arm's synthetic disturbance peaks at 0.44 s. Every cell is the smallest gap found in mm for the synthetic arm trace. Negative values mean interference.

| Nominal edge | Head fixed | Together, 0.44 s | Earlier, 0.61 s | Later, 0.71 s |
| ---: | ---: | ---: | ---: | ---: |
| 22 mm | −0.067 | −3.131 | −0.800 | −0.189 |
| 23 mm | 0.775 | −2.317 | 0.036 | 0.652 |
| 24 mm | 1.617 | −1.502 | 0.872 | 1.492 |
| 25 mm | 2.459 | −0.688 | 1.707 | 2.333 |

The 25 mm edge is the only one of these four that clears the entire 0.61–0.71 s timing window on both the prediction and the synthetic trace. The calculated lower bound is 1.317 mm, rounded down. The 24 mm earlier case illustrates why both traces matter. The predictor gives 1.069 mm, while the test trace gives 0.872 mm.

These results use an existing synthetic regression case. The comparisons reuse that case and do not establish success on a new physical gesture. The delay changes the head motion alone. A motor command should never be inferred from this review.

## Review from a phone

Open **Run on GitHub** above and choose **Run workflow**. Adjust the yaw amplitude and optionally include another whole-mm edge height. The standard comparisons remain present. Download the run's artifact and extract it. Open **Kibi-Wave.html** in a browser, select a cell or change the motion source, then scrub or play the wave. The 3D view supports orbiting. A flat projection works when WebGL is unavailable. The HTML is self-contained. The repository's [review.html](review.html) is the unpopulated template.

The job summary gives the comparison without a download. Artifacts stay on GitHub for 14 days. A green job means the calculations and independent checks finished consistently. Intentional collisions remain visible in the table. The workflow has read-only repository access.

## Reproduce locally

From the repository root, use Python 3.12. The first three commands need only standard Python. Output directories must be new.

```sh
python -m unittest discover -s research/shoulder -v
python -m unittest discover -s research/wave -v
python research/wave/run.py runs/quick
```

For the complete run on Linux, use the [pinned Mango checkout](../mango/#reproduce-separately). Only its two verified Python modules are needed for joint transforms. Install the following packages in a separate Kibi environment. The optional flags can also be used individually.

```sh
python3.12 -m venv .venv
.venv/bin/python -m pip install mujoco==3.3.7 cadquery==2.7.0 cadquery-ocp==7.8.1.1.post1
.venv/bin/python research/wave/run.py runs/full --mango ../mango --mujoco --cad
(cd runs/full && sha256sum -c SHA256SUMS)
```

Use `--turn 0` for a stationary head or `--edge 17` for the deliberate 5 mm drop. The defaults come from [study.json](study.json) and the [original dimensions](../workflow/proposed-record.json). Each run includes resolved inputs, hashes, tool versions, joint traces, sample gaps, minimum and first shortfall poses, the timing calculation and a checksum manifest. Skipped engines are null in `wave.json`. Each XML describes the two joints in metres and radians. STEP compounds use mm and represent the worst pose of each trace. The cover and arm share a pivot and intentionally overlap. These are clearance envelopes, unsuitable for fabrication.

## How the checks connect

1. **Motion.** [Mango](https://github.com/keivalya/mango/tree/46da2b5dad82918612321c8335a8a0e42a31316b) resolves timestamped lift and yaw commands via virtual encoder counts. Compare the arm tip and head rim against independent trigonometry at knots and midpoints. A reversed lift must fail. The setup interval is discarded. Sampled lift demands drive the [one-axis estimator](../shoulder/calibrate.py) using its original hold convention. Only the first observed arm angle initializes the prediction. Head yaw tracks its ideal target exactly.
2. **Geometry.** The right shoulder is the origin. The arm rotates about −Y from −Z, and the head about +Z through the box centre. Use the earlier stressed dimensions with 19 mm overhang and 1 mm less edge height. The 96 × 64 × 80 mm box is centred 29 mm inboard. A 70 mm centreline with 7.5 mm radius and round ends encloses the previous cylinder. Add a 12 mm radius spherical shoulder cover. Only head versus arm and head versus cover are tested.
3. **Continuous gap.** [geometry.py](geometry.py) transforms the segment into box coordinates, splits it at face planes and minimizes a quadratic on each piece. Subtract the arm radius from centreline distance. For interference this value is a proxy, bounded below by minus the radius. Between samples, arm and yaw angles interpolate linearly. The gap can shrink by at most arm length times angular travel plus head half-diagonal in XY times yaw travel, in radians. Half this sum bounds change to the nearer endpoint. Subdivide candidate intervals until the minimum is bracketed to 0.005 mm. The first possible and first detected shortfall times bracket the threshold crossing. A near miss within numerical uncertainty is unresolved.
4. **Timing window.** Sample 11 peak times at 10 ms spacing. Each yaw pulse rises linearly for 0.34 s and returns over 0.34 s. Any intermediate peak is within 5 ms of a tested one. Deduct the head radius times maximum yaw speed times 5 ms, plus an angular rounding allowance, from the smallest lower bound. This costs about 0.3854 mm. The bound assumes the same two arm traces, constant geometry and ideal head tracking.
5. **Independent checks.** [bridges.py](bridges.py) uses MuJoCo for pair distances at original samples, minimum poses and detected shortfalls. It does no dynamic integration. With a centreline inside the box, only the overlap classification is comparable. CadQuery reimports every exported STEP, measures both pairs and checks intersection volume for substantial overlap. These tools share the shape assumptions. The interval calculation is Kibi's own.

**Still open.** Real actuator tracking, mechanical play, head shape, wiring, ears, fixture geometry, loads and heat are unmeasured. The next useful experiment is a fresh gesture with a different relative timing and measured joint angles. Recheck before treating the gap as a design allowance.
