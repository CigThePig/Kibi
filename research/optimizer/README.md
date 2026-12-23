# Can Kibi turn and wave together?

[Project](../../README.md) · [Run on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/optimizer.yml) · [Inputs](inputs.json) · [Saved result](results/summary.md) · [Earlier study](../wave/)

**Yes, in this model.** Cut a chamfer 4 mm deep and 8 mm wide along both lower side edges of the head. The head can then peak at the same moment as the arm. Height, shoulder span, reach, the 26° turn and the gesture speed stay as they were. No hardware has been measured.

![Closest moments and the effect of delay](results/comparison.svg)

All rows use the same 360 cases per gesture. Each value is the smallest gap in mm between moving parts. Negative values are overlap and the target is 1 mm.

| Design | Head delay | Nominal | Worst, original wave | Worst, unseen gesture | Result |
| --- | ---: | ---: | ---: | ---: | --- |
| Baseline, 25 mm edge and 18 mm overhang | 0 ms | 1.15 | −1.09 | −1.31 | Fails |
| **Recommended, 4 mm cut** | **0 ms** | **4.41** | **1.91** | **1.67** | **Passes** |
| Nearest failure, 2 mm cut | 0 ms | 2.78 | 0.29 | 0.06 | Fails |
| Delay only, no cut | 200 ms | 3.83 | 1.04 | 0.19 | Fails the unseen gesture |
| Runner-up, 2 mm cut and head 1 mm higher | 0 ms | 3.59 | 1.10 | 0.87 | Fails the unseen gesture |
| Largest margin, 6 mm cut, head 1 mm higher, shoulders 2 mm out | 270 ms | 11.18 | 8.62 | 7.97 | Passes |

- **What blocks a simultaneous turn.** The turn swings the rear lower corner of the head out by about 9 mm, over the raised arm. The cut removes that corner.
- **How little is enough.** With nothing else changed, the cut must be about 2.9 mm deep for the original wave and 3.2 mm for the unseen one. These depths were found after scoring and are guidance, not new winners.
- **What it costs.** 2,048 mm³ of head volume, half on each side. Nobody has checked what sits behind it.
- **Timing freedom.** With the cut, every delay from 0 to 270 ms clears the target on both gestures, including the declared errors.

## Run it from a phone

This works once the workflow is on the default branch. Open **Run on GitHub**, choose **Run workflow**, and pick a dimension and its new value. Read the job summary, then download the artifact and open **Kibi-Turn.html**. It works offline. On a pull request, the quick search runs by itself. Adding the label `full-search` runs all 2,800 candidates.

Artifacts stay for 30 days. A green job means the calculation finished and its checks agree. Read the summary to see whether a design passed. An interrupted run is marked incomplete and has no recommendation.

## Run it locally

Use Python 3.12 from the repository root. Output folders must be new. The Mango checkout is [described here](../mango/#reproduce-separately).

```sh
python3.12 -m venv .venv
.venv/bin/python -m pip install -r research/optimizer/requirements.txt
.venv/bin/python -m unittest discover -s research/optimizer -v
.venv/bin/python research/optimizer/optimize.py runs/quick --mode quick
.venv/bin/python research/optimizer/optimize.py runs/full --mode full --mango runs/mango --mujoco --cad
.venv/bin/python research/optimizer/optimize.py runs/thick-arm --set arm_radius_mm=8
.venv/bin/python research/optimizer/optimize.py --recalculate research/optimizer/results/record.json
node research/optimizer/check_review.cjs runs/full/Kibi-Turn.html
```

A run without the three engines is headed "Not fully checked". On four cores it takes about 40 s in quick mode, and the full run with every engine takes about 75 s. The browser check needs Playwright. `candidates.csv` has every candidate, `designs.csv` has the 100 shapes on their own, `record.json` replays the run and `step/` holds the worst poses.

## Rules fixed before scoring

[inputs.json](inputs.json) was committed before any candidate was scored. It sets the grid, the cut, the error ranges, the selection rule and the unseen gesture. One line on overshoot placement was added afterwards, also before scoring. Existing dimensions are read from the [project record](../workflow/proposed-record.json) and the [earlier study](../wave/study.json).

- **Pass.** A lower bound of at least 1 mm in every case, on both the predicted and the synthetic arm. Values within the 0.005 mm numerical band stay unresolved. Three of 2,800 did. Delays of 260 and 270 ms need up to 30 ms of held arm angle after the recording ends in their late-timing cases. The tables flag them.
- **Choice.** Least delay, then fewest grid steps from the reference, then fewest changed dimensions. One step is 1 mm of edge, 1 mm of overhang or 2 mm of cut.
- **Errors.** Nominal size, the existing stress and all eight combinations of ±1 mm edge, ±1 mm overhang and ±0.5 mm arm radius with a cut 0.3 mm too shallow. Each is combined with ±20 ms timing, ±1.5° turn and a 1.5° arm overshoot. These ranges are assumptions.
- **No double counting.** Overshoot applies to the prediction only. The synthetic arm already contains its own disturbance.
- **Unseen gesture.** A double wave while the head turns 26° one way and then the other, with a slower arm response and two disturbances. The shortlist is saved and hashed before it is scored. Nothing was retuned afterwards.

The choice depends on how changes are priced. If every millimetre costs the same, the runner-up wins the original wave, and the unseen gesture then rejects it. If no cut is allowed, the shortest delay is 40 ms, with the head 1 mm higher and the shoulders 2 mm further out. That design was not on the shortlist, so it has no unseen result.

## How the checks connect

1. **Shape.** The head is a box with two chamfers fixed to it. Zero depth reproduces the original box to 1e-9 mm. The arm is a capsule and the shoulder cover a sphere. The head stays centred, so less overhang moves both shoulders outward.
2. **Between frames.** Each distance changes no faster than arm travel plus head travel. Intervals are halved until none can hide a smaller gap. Every candidate gets this bound, so there is no approximate screen.
3. **Between error cases.** For finalists, a second bound covers every value inside the size, timing, turn and overshoot ranges, including overshoot at any moment. The 4 mm cut keeps at least 1.90 mm on the original wave and 1.66 mm on the unseen one.
4. **Separate reference.** Another solver, with none of the bounds or caching, repeated 60 rejected and 20 accepted candidates and 6,480 cases of a small grid. It reproduced each saved gap at its own moment and found nothing below a claimed bound, so there was no wrong result and no missed pass.
5. **Other engines.** MuJoCo measured finalist replays from its own hull and joints. CadQuery built the cut from its dimensions, exported and reimported STEP, and compared the cut faces. Mango replayed the commanded joints. MuJoCo and CadQuery agree on every distance within 0.0001 mm. When a centreline is inside the head, only overlap is compared.

The scheduled delay is a label. At 0 ms the head peaks exactly with the synthetic arm. It peaks 90 ms before the predicted arm, which stays within 0.5° of its top from 0.28 to 0.53 s.

**Placeholder ear and cable.** Neither changes the recommendation. The ear moves the largest-margin design to a 100 ms delay. The cable limits the most spacious designs at 2.4 mm, against the shoulder cover, and moves the largest-margin choice to a 4 mm cut with no delay. A cable envelope says nothing about bend life or routing.

## Why this could be wrong

The strongest reason is the arm. The study keeps it in one plane beside the head. At the limiting moment the closest point of the head is 2.5 mm behind that plane, or 2.5 mm in front when the head turns the other way. Moving the arm towards it costs about 0.27 mm of gap per millimetre. About 2.4 mm of arm drift forward or back would use up the margin. An arm peak near 124° would too. The highest arm angle in these synthetic motions is 123.0°.

**Measure this first.** Record the loaded arm's real peak angle while the head turns. Above about 124°, the 4 mm cut is no longer enough when the other errors are at their worst.

Also open are the torso, neck, drives, head contents, real ears and wiring, and the true head shape. The earlier review draws Kibi's face on the rear side of the stated frame. This one puts it at the front. The box is symmetric, so no earlier number changes.

## Mistakes that became tests

| What went wrong | Check now |
| --- | --- |
| Spare arm angle was quoted from the original wave alone | Limits use the worse of both gestures |
| A break-even search missed a failing band between two passing ends | The search walks outward to the first failure |
| MuJoCo ignored the moving cable's pose | All pairs are compared while the cable moves |
| An overly tight MuJoCo setting returned zero distances and crashed | Clear parts must match to 0.00001 mm |
| Distances cannot reveal a reversed turn, because the head is symmetric | A landmark check, plus the uneven ear |
| A headline still claimed clearance after the unseen gesture failed | The headline follows the final evidence |
| Unresolved or partly checked runs still announced "Yes" | Only a design that passed every check earns that headline |
| A near-threshold result was called a solver disagreement and stopped the run | The reference must refute the saved gap itself, and tampered rows are still caught |
| A module loaded only after another had set its path | Each module is imported alone |

The suite also covers a collision between clear end poses, wrong units, zero cut, a cut left in the wrong frame, a new limiting pair, a near-threshold gap, a truncated turn, missing evidence, leakage from the unseen gesture and an empty result.
