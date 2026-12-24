# Kibi's first moving upper body

**Try B2, the shoulder with the servo at the joint, as a passive fit model first.** Only B2 passes all the simulated checks. A2, with both servos in the torso, has slightly more room at the head. It fails to settle after a wave, which rules it out before hand accuracy can decide the comparison.

Everything here is simulation. Nothing has been built, bought or measured.

[Watch the 20-second video](results/Kibi-Upper-Body.mp4) · [Download the interactive model](results/Kibi-Upper-Body.html?raw=1) · [Run it on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/upper-body.yml) · [Plan the first measurement](measurements/)

[![Kibi waving, the closest moment, and both shoulders from inside](results/preview.png)](results/Kibi-Upper-Body.mp4)

**On a phone.** Download the interactive model and open it in a browser. It works offline. Drag to turn, pinch to zoom, tap a part to name it. *Worst head gap* jumps to the hardest instant, *Inside the shoulder* opens the mechanism, and switching design keeps the time and the view. The blue outline is the requested pose. The solid robot is the simulated one.

## Result

A2 keeps both servos in the torso and turns the arm through a miter gear pair. B2 carries one servo on the shoulder and turns the arm directly. A1 and B1 are the first layouts.

| | A2, torso drive | B2, shoulder servo | A1 | B1 |
| --- | ---: | ---: | ---: | ---: |
| Every declared limit | fail | pass | fail | fail |
| Smallest head gap with worst errors | 1.80 mm | 1.62 mm | 1.80 mm | −1.24 mm |
| Hand error, RMS, worst gesture | 1.70 mm | **0.78 mm** | 4.62 mm | 4.93 mm |
| Highest tested load passing the four-case motion scan | failed at 20 g | 40 g | | |
| Mass moved by the first axis | **11.3 g** | 31.1 g | 11.3 g | 24.1 g |
| Reach beyond PR 1's shoulder width | **0 mm** | 11.5 mm | 0 mm | 10.7 mm |
| Steps to swap a shoulder servo | 9 | 10 | 9 | 10 |
| Parts for both shoulders, mostly estimated | CA$297 | CA$244 | CA$297 | CA$234 |

The main comparison uses empty hands and a 20 g load across 14 drive cases. A separate four-case motion scan increases the load in 10 g steps. A2 fails at the first step, 20 g. B2 passes at 40 g and misses the settling limit at 50 g. Physical payload capacity remains unknown. In a separate check with PR 1's 50 g reference arm, B2 passes and A2 fails on tracking, overshoot and settling.

Peak shoulder motor demand in the nominal case is 22 mN·m for A2 and 43 mN·m for B2. A2's head motor peaks at 55 mN·m during the double wave. The largest sustained (RMS) demand in any case is about 16 mN·m. All motors together peak at 1.3 W for A2 and 1.2 W for B2. The STS3032 data sheet gives 147 mN·m rated and 441 mN·m stall. No thermal test supports the rating in a closed shell.

### Why the recommendation changed

The first score allowed missing settling times to pass. Both replayed waves now use the end of the requested stroke and require at least 400 ms of observation. In the sluggish drive case with 20 g in hand, A2's side joint is still 2.59° from target after 440 ms. The allowed error is 1.5° within 400 ms. B2 settles in 64 ms in that case. Failing a gate takes precedence over the head gap and hand error.

The miter calculation now matches the rolling direction at the pitch point, including when the fork turns. The CAD and re-imported STEP assemblies both have to show engagement over the gear seat, support under both yaw servo tabs and engagement in the stationary socket. The B2 clamp screw and plate clear the fixed boss by 0.50 and 0.40 mm respectively, against a 0.30 mm minimum. The model assumes bonds at the gear seat and head rails. Their strength remains untested.

### What remains uncertain

- **Shoulder position.** The fore/aft study shifts the shoulder and arm together relative to the head. A 1.3 mm pivot offset and a hand bending by 1.3 mm have different effects. The [measurement plan](measurements/) records them separately. Moving the pivot cannot cure A2's settling failure.
- **The yoke.** B2's yoke was made 0.8 mm slimmer on each side after its first scoring. [Amendment 4](experiment.json) records how this affected the original comparison. The revised result uses the slimmer yoke.
- **The clamp.** B2's hub is assumed to grip the servo spline without slack. In the four-case scan it still passes with 1° of slack. At 1.5°, about 2 mm at the hand, it misses the settling limit too, and then neither design passes.
- **Motors.** Inertia and friction ranges come from published fits of similar servos. The stiffness range is a guess. A powered test would be needed to verify settling.

### What changed after testing

A1 and B1 both failed. The redesigns send each command 20 ms early with a planned voltage lead. A2 also has shimmed gears and plays the waves eased and 10% slower. B2 has the stronger STS3032, a clamped hub and a slimmer yoke, and plays the waves eased at full speed. The size of every gesture stayed the same.

The nested frameless motor was not taken further. Its link would have to cross the motor ring for 19° of the raise ([section](results/nested-section.svg)).

## How far to trust it

- **PR 1 is reproduced first.** Its code still gives −1.09 and −1.31 mm uncut, and 1.91 and 1.67 mm with the cut. The gaps above differ because this study uses new gestures, adds placement errors and simulates the overshoot PR 1 assumed.
- **Requested and achieved motion stay separate.** Each run starts once and integrates motor, gear play, flex, gravity and limits every 0.1 ms. Overshoot, lag, droop and play come from the simulation. Zero error, timing, head turn, fore/aft placement and size errors are added afterwards.
- **Gaps are bounded between samples.** The bound uses rounded or simplified outer shapes that contain every solid. At the closest poses the solids as drawn are 5.2 to 5.6 mm apart, where the worst-size shapes give 1.6 to 1.8 mm.
- **Second methods agree.** Static hold matches a hand calculation to 0.001%, MuJoCo's motion to 0.00001°, and distances from MuJoCo and the CAD kernel to 0.00001 mm. The STEP files were read back and measured. A disagreement stops the run.
- **The reserved gesture has already been seen.** The original [frozen shortlist](frozen.json) and [first score](results/reserved.json) remain unchanged. The corrected model replays it as an exploratory check. An independent validation would need a new, unseen gesture.

The simulation omits flex of the printed yoke and fork, wear, heat, noise, wire fatigue, walking and safety. The 1 mm target has no safety meaning. All assumed ranges, limits and amendments are in [experiment.json](experiment.json), and data sheets are in [sources.json](sources.json).

### Known costs of B2

- It needs a pod around the shoulder that PR 1's 12 mm cover does not allow ([amendment 1](experiment.json)).
- The servo plug is too large for the 6 mm hollow shaft. The lead must be threaded and crimped again.
- The cradle blocks the driver to the upper shell screw, so the arm comes off before the torso opens.

## Height and layout

The robot is 250 mm tall without the bow. That leaves 83 mm for the legs, 74 mm for the torso, 13 mm for the neck and 80 mm for the head. The legs are placeholders. The sketch suggests a head about 105 mm deep instead of 64 mm. That made no difference to the closest gap.

![Dimensioned front and side view](results/views.svg)

[Parts list with mass, price and confidence](results/parts.csv) · [Full record](results/record.json)

## Run it again

From the repository root with Python 3.12.

```sh
python3 -m venv .venv && .venv/bin/pip install -r research/upper-body/requirements.txt
.venv/bin/python research/upper-body/compare.py quick runs/quick          # about 2 minutes
.venv/bin/python research/upper-body/compare.py full runs/full            # about 13 minutes
.venv/bin/python research/upper-body/compare.py quick runs/heavy --set hand_load_g=40
.venv/bin/python -m unittest discover -s research/upper-body              # about 2.5 minutes
```

The quick run uses four of the fourteen drive cases and never reports a pass. A full run with `--set` uses the same verification steps as the baseline, including the STEP round trip, sensitivity checks and exploratory replay. It is labelled as a trial. With Node, Playwright and ffmpeg installed, `node research/upper-body/check_viewer.cjs runs/full` tests the page and `node research/upper-body/film.cjs runs/full` makes the video.

**From a phone.** After this study is on `main`, open [the workflow](https://github.com/CigThePig/Kibi/actions/workflows/upper-body.yml), tap *Run workflow*, and pick an input such as `hand_load_g` with a value. GitHub offers that button only for workflows on the default branch. **Before merging**, add the label `full-search` to the pull request to start the full run. The artifact holds the page, video, STEP assemblies, all motion traces, parts list and hashed record.

A green job means the calculation finished and its checks agree. Read the summary to see whether a design passed.

<details>
<summary>What each file does</summary>

| File | Purpose |
| --- | --- |
| `experiment.json` | Rules, limits, uncertainty, scoring order and reserved gesture, committed before scoring |
| `design.json`, `candidates.json` | The one set of dimensions, and the changes that make each design |
| `design.py`, `solids.py` | Joint frames, collision shapes, and the CAD solids built from the same numbers |
| `drive.py`, `moves.py` | Motor and joint simulation, gestures |
| `gaps.py`, `scan.py`, `judge.py` | Distances, bounds between samples, limits and verdicts |
| `fit.py`, `parts.py` | Overlap, packaging, assembly order, tool and plug access, parts list |
| `explore.py`, `verify.py`, `legacy.py`, `nested.py` | Sensitivity, second methods, PR 1 replay, nested motor |
| `compare.py`, `view.py`, `viewer.html` | The whole run and the phone page |
| `test_checks.py`, `test_solids.py` | Tests, including a swapped joint, a hit between clear frames, a weak drive, blocked mounts and cables, and missing evidence |

Angles are in degrees and lengths in millimetres. X points to the robot's right, Y forward and Z up, from the yaw axis at pivot height. Arms hang down at zero. Positive *side* lifts either arm outward, and positive *front* lifts it forward.

</details>
