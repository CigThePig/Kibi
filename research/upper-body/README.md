# Kibi's first moving upper body

**Build the shoulder with the servo at the joint (B2) first, as a passive fit model. In simulation it beats the torso drive (A2), but only narrowly.** Both designs complete every gesture and keep more than the 1 mm target from the head. Their head gaps are too close to separate, so the rules fixed before scoring go to hand accuracy, where B2 is twice as good. If B2's hand drifts 0.3 mm further fore or aft than assumed, the same rules pick A2.

Everything here is simulation. Nothing has been built, bought or measured.

[Watch the 20-second video](results/Kibi-Upper-Body.mp4) · [Download the interactive model](results/Kibi-Upper-Body.html?raw=1) · [Run it on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/upper-body.yml) · [Plan the first measurement](measurements/)

[![Kibi waving, the closest moment, and both shoulders from inside](results/preview.png)](results/Kibi-Upper-Body.mp4)

**On a phone.** Download the interactive model and open it in a browser. It works offline. Drag to turn, pinch to zoom, tap a part to name it. *Worst head gap* jumps to the hardest instant, *Inside the shoulder* opens the mechanism, and switching design keeps the time and the view. The blue outline is the requested pose. The solid robot is the simulated one.

## Result

A2 keeps both servos in the torso and turns the arm through a miter gear pair. B2 carries one servo on the shoulder and turns the arm directly. A1 and B1 are the first layouts.

| | A2, torso drive | B2, shoulder servo | A1 | B1 |
| --- | ---: | ---: | ---: | ---: |
| Every declared limit | pass | pass | fail | fail |
| Smallest head gap with worst errors | 1.80 mm | 1.62 mm | 1.80 mm | −1.24 mm |
| Hand error, RMS, worst gesture | 1.70 mm | **0.78 mm** | 4.62 mm | 4.93 mm |
| Heaviest hand load that still passes | 20 g | 60 g | | |
| Mass moved by the first axis | **11.3 g** | 30.8 g | 11.3 g | 23.9 g |
| Reach beyond PR 1's shoulder width | **0 mm** | 11.5 mm | 0 mm | 10.7 mm |
| Steps to swap a shoulder servo | 9 | 10 | 9 | 10 |
| Parts for both shoulders, mostly estimated | CA$297 | CA$244 | CA$297 | CA$234 |

With PR 1's 50 g reference arm in place of the 6 g designed one, B2 still passes and A2 fails on tracking, overshoot and settling. That check and the hand-load limits use four drive cases.

Peak motor demand in the nominal case is 22 mN·m for A2 and 43 mN·m for B2. The largest sustained (RMS) demand in any case is about 16 mN·m. All motors together peak at 1.9 W for A2 and 1.2 W for B2. The STS3032 data sheet gives 147 mN·m rated and 441 mN·m stall. No thermal test supports the rating in a closed shell.

### What could change the decision

- **The yoke.** B2's yoke was made 0.8 mm slimmer on each side after its first scoring. With the wider yoke its gap was 1.30 mm and A2 won. The change is recorded as [amendment 4](experiment.json).
- **Drift at the hand.** Both designs are assumed to sit within 1 mm fore and aft. At 1.3 mm for B2 alone, the head gaps no longer tie and A2 wins. B2 still clears 1 mm at 3 mm of drift.
- **The reserved gesture.** Both designs pass it. Judged on that gesture alone A2 would win, because its head gap is 3.48 mm against 2.27 mm.
- **Gears.** A2 passes only if its miter pair is shimmed to 0.05 mm of play. At 0.06 mm it is unresolved. The maker allows 0 to 0.30 mm, and then A2 fails.
- **Drives.** B2 leads in 13 of 14 drive cases. With no play anywhere in either drive, the hand errors tie and A2 wins on moving mass. Slack of up to 1.5° in B2's hub does not change the order. On a 4.8 V supply instead of 6 V, a quick check finds that A2 overshoots too far and finds no failure in B2.

Rotor inertia, friction and stiffness of the servos are provisional. The inertia and friction ranges come from published fits of similar servos. The stiffness range is a guess.

### What changed after testing

A1 and B1 both failed. They overshot by up to 9° and 11°, A1 loaded its gears to 184 mN·m against 82 allowed, and B1 hit the head. The redesigns send each command 20 ms early with a planned voltage lead. A2 also has shimmed gears and plays the waves eased and 10% slower. B2 has the stronger STS3032, a clamped hub and a slimmer yoke, and plays the waves eased at full speed. The size of every gesture stayed the same.

The nested frameless motor was not taken further. Its link would have to cross the motor ring for 19° of the raise ([section](results/nested-section.svg)).

## How far to trust it

- **PR 1 is reproduced first.** Its code still gives −1.09 and −1.31 mm uncut, and 1.91 and 1.67 mm with the cut. The gaps above differ because this study uses new gestures, adds placement errors and simulates the overshoot PR 1 assumed.
- **Requested and achieved motion stay separate.** Each run starts once and integrates motor, gear play, flex, gravity and limits every 0.1 ms. Overshoot, lag, droop and play come from the simulation. Zero error, timing, head turn, fore/aft placement and size errors are added afterwards.
- **Gaps are bounded between samples.** The bound uses rounded or simplified outer shapes that contain every solid. At the closest poses the solids as drawn are 5.2 to 5.6 mm apart, where the worst-size shapes give 1.6 to 1.8 mm.
- **Second methods agree.** Static hold matches a hand calculation to 0.001%, MuJoCo's motion to 0.00001°, and distances from MuJoCo and the CAD kernel to 0.00001 mm. The STEP files were read back and measured. A disagreement stops the run.
- **The new gesture was opened once.** The shortlist and predictions were [hashed](frozen.json) first. The [first score](results/reserved.json) is kept. Six of eight predictions held. Both head gaps were larger than predicted.

Not covered: flex of the printed yoke and fork, wear, heat, noise, wire fatigue, walking and safety. The 1 mm target has no safety meaning. All assumed ranges, limits and amendments are in [experiment.json](experiment.json), and data sheets are in [sources.json](sources.json).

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

The quick run uses four of the fourteen drive cases and never reports a pass. With Node, Playwright and ffmpeg installed, `node research/upper-body/check_viewer.cjs runs/full` tests the page and `node research/upper-body/film.cjs runs/full` makes the video.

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
