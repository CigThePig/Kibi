# Which legs should Kibi get first?

**For the 250 mm greeting, prototype the two-servo legs with SC09 servos first.** One servo leans the body from foot to foot. The other bends both knees through a linkage that keeps the feet level. In simulation this Kibi stands on its own feet, shifts its weight, turns its head, waves and settles. A complete robot comes to about **CA$906**, somewhere between CA$512 and CA$1,248.

Nothing has been built, bought or measured on hardware.

**Height is open.** The [Cup Test and character study](offering/) compares 325 and 350 mm mock-ups with working elbow geometry, a six-second offer and a separate static load estimate for both leg layouts. The larger designs need their own dynamic and price comparisons. All scores, prices, videos and print files below refer to the frozen 250 mm greeting.

[Get the 29-second video](results/Kibi-Full-Body.mp4?raw=1) · [Download the interactive model](results/Kibi-Full-Body.html?raw=1) · [Run it on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/full-body.yml) · [Plan the first test](measurements/)

<img src="results/greeting.gif" width="360" alt="Kibi shifts its weight, turns its head, waves and settles, in simulation at real speed">

- **Biggest uncertainty.** Free play in the printed leg joints. The model assumes 0.8° at each foot. The simulated greeting survives up to 5° on its own. Play also tips Kibi forward, and from 3° on it costs the first hard case.
- **First test.** Print the legs without motors, load them with coins and tip the stand until Kibi rocks. The pointer should jump **2.7 mm**, between 1.4 and 5.4 mm. It costs about CA$32 with a printer at hand.
- **What would change the plan.** Kibi falling over instead of rocking. That means 3° of play or more, where the two-servo legs lose their lead in the hard cases. Tighten the pins and repeat. If it still falls, move to the ten-servo legs.

**On a phone.** Download the interactive model and open it in a browser. It works offline. Drag to turn, pinch to zoom, and drag the time bar. Pick a design and a trial. *Shells* shows the mechanism inside, *Balance* the force on each foot, *Requested arms* the planned pose, and *Take apart* pulls the legs into their parts.

## Result

| | Two servos, SC09 | Two servos, STS3032 | Ten servos, SC09 | Ten servos, STS3032 |
| --- | ---: | ---: | ---: | ---: |
| Verdict | **feasible, chosen** | feasible | feasible | out |
| Motors in the legs / whole robot | 2 / 7 | 2 / 7 | 10 / 15 | 10 / 15 |
| Mass | 334 g | 350 g | 473 g | 552 g |
| Each foot | 48 × 24 mm | 48 × 24 mm | 50 × 31 mm | 53 × 31 mm |
| Leg parts | **CA$70** | CA$165 | CA$188 | CA$667 |
| Whole robot, shipped and taxed | **CA$906** | CA$1,012 | CA$1,036 | CA$1,563 |
| Required trials | 26 of 26 | 26 of 26 | 26 of 26 | 21 of 26 |
| Hard cases | 17 of 20 | 17 of 20 | 16 of 20 | 0 of 20 |
| Fresh random cases | 31 of 40 | 34 of 40 | 8 of 40 | 0 of 40 |
| First push that knocks it over | 100 mN·s | 100 mN·s | 150 mN·s | none up to 150 mN·s |
| Servo power during the greeting | 0.50 W | 0.36 W | 1.42 W | 0.91 W |
| Hand wobble while waving | 1.9 mm | 1.9 mm | 1.4 mm | 1.3 mm |
| How it fails | Settles too slowly on a sloped table with everything worn | The same | Falls in the two worst combinations | The arms strike the wider thighs |

Both leg types repeat the same trials under the same upper body. The hard cases play the full greeting with 20 g in the hand under worn gears, a weak supply, a slow link, a sloped table, extra weight or several of these at once. The fresh cases were drawn at random after the designs were frozen. The [summary](results/summary.md) lists every failure with its trace, and the [record](results/record.json) holds the code revision, seeds and settings.

### Why two servos

The ranking was fixed before tuning: meet every requirement, then survive the most hard cases, then cost the least. Three designs meet every requirement. Their hard-case scores of 17, 17 and 16 count as equal under the rule, so price decides.

The fresh cases were not part of that rule, but they point the same way more strongly. The ten-servo legs load their feet unevenly once their servos are zeroed more than about 0.5° off. Careful calibration would narrow that gap. Nobody falls in any of the 40.

Three results speak against the choice or complicate it:

- **The ten-servo legs take harder pushes.** The first push that knocks them over is 150 mN·s, against 100 for the two-servo legs. They can also take a step.
- **The balance correction is a trade.** It raises the hard cases from 11 to 17. After a push it keeps Kibi busy longer, so the largest push followed by calm within a second drops from 60 to 40 mN·s.
- **Stronger servos do not rescue the ten-servo legs.** They widen the thighs, the hanging arms strike them, and the resting hands overlap the hips. Keeping Kibi's proportions rules that version out.

Two mixed versions were tried as well. A stronger squat servo alone settles in 1.43 s instead of 1 s from one starting lean. Stronger hips and ankles alone meet the same arm problem.

### What each design gives up

| | Two-servo legs | Ten-servo legs |
| --- | --- | --- |
| Shifts weight | Leans the torso over a foot at the waist | Slides the hips sideways over a level torso |
| Bends and returns | One servo turns both thighs. Gears at the knees mirror the shins, and rods keep the feet level | Hip, knee and ankle turn together |
| Gives up | Standing on one foot, stepping, leaning forward or back, and any correction at the ankles | Price, 139 g more weight, slim legs, and room to service the servos |
| Falls when | Pushed backward with 100 mN·s. Only the length of the foot resists | Worn gears, weak servos and extra weight add up in ten joints |

Kibi turns its head toward someone. Neither leg type turns the whole body. Six other layouts were ruled out on paper for space, price or missing motion ([layout table](results/screen.json)).

**The ten-servo legs can take one step.** This was tried after the designs were frozen and does not count in the ranking. They move the weight onto the left foot, lift the right one 4.5 mm, set it down 10 mm ahead and stand evenly again. That works in 13 of 20 conditions. Two of the three worst combinations end in a fall, and any longer or higher step tried brings the thigh into the hanging arm. It is one slow step of five seconds, not walking ([numbers](results/step.json)). The two-servo legs cannot lift a foot, because one servo moves both thighs.

## Which servos

| | SC09 (Feetech SCS0009) | STS3032 | MG90S | XL330 |
| --- | ---: | ---: | ---: | ---: |
| Price, one unit | CA$12.92 | about CA$57.50 | CA$3.72 | CA$39.52 |
| Rated / stall torque | 74 / 226 mN·m | 147 / 441 mN·m | unknown / 216 | unknown / 520 |
| Mass | 13.2 g | 20.6 g | 12.2 g | 18 g |
| Position feedback | 0.29° potentiometer | 0.09° magnetic encoder | none | 0.09° magnetic encoder |
| Use here | Both leg joints | Shoulders and neck, as in B2 | Ruled out, reports nothing | Ruled out, too large for the hips |

The SC09 has the STS3032's outline within 2.3 mm and speaks a similar serial protocol, so one bus carries both. The squat joint needs 26 mN·m to stand and 86 mN·m at the bottom of a 10 mm bend. That is 35% of the SC09's rating to stand and 117% for the moment at the bottom.

**In the B2 shoulder, the SC09 can replace only the two front servos.** That saves about CA$89 and passes PR 2's own checks. In the side and yaw joints it overshoots or lags beyond the limits ([swap results](results/swaps.json)). The prices here keep all five STS3032s.

Sources and what was read directly are in [sources.json](sources.json). Prices are from 23 December 2026.

## What it costs

| CA$ | Low | Expected | High |
| --- | ---: | ---: | ---: |
| Two-servo legs | 37 | 70 | 149 |
| Electronics PR 2 left unpriced | 80 | 150 | 181 |
| B2 upper body | 281 | 439 | 514 |
| Shipping, five or six orders, and tax | 114 | 247 | 403 |
| **One complete robot** | **512** | **906** | **1,248** |
| Bought once: charger and bench adapter | 37 | 37 | 56 |

PR 2's list still adds up: CA$243.62 for the shoulders and CA$97.66 for the shared parts make CA$341.28, and five STS3032s are CA$190 of that. A test repeats the sum. The upper body costs about CA$98 more here because the servo's street price has risen from the CA$38 in that list to about US$40.

Printed parts, wiring and small hardware are estimates. Duties, failed prints, spares and finishing are unknown and not included. Every row has a link and a price type in [prices.csv](results/prices.csv).

## Does it fit?

![Cuts through both leg types at their tightest poses](results/sections.svg)

The 83 mm for the legs, the 74 mm torso, the 13 mm neck and the 80 mm head stay as they were. Both leg types fit with SC09 servos. The two-servo legs keep at least 1.5 mm between moving parts in every pose checked. The ten-servo legs come down to 0.54 mm at the pelvis. Between the poses, the check proves the required 0.3 mm along the whole way. With STS3032 servos in every joint, the ten-servo hips grow into the resting hands by 7.8 mm³ each.

Making the legs taller would not help. With 15 mm more, the two-servo Kibi tips over at 8.5° instead of 9.4°, and the hands hang 15 mm higher. A battery anywhere from none to 60 g changes that angle by less than 0.2°.

The upper body changes in one way: four screw holes in the bottom of the torso shell. The battery, regulator, IMU and controller sit in the space PR 2 left empty.

## How far to trust it

- **Nothing holds Kibi up.** The base floats freely. The feet touch the floor at eight points each, with friction. Joints move only through servo commands at 100 Hz, with delay, gear play, limited torque and a sagging supply. Each trial runs from its written start to its end without a reset.
- **Second methods agree.** Contact force under the feet matches the weight to 0.0001 N. The centre of mass from the CAD and from the physics differ by 0.003 mm. The torque that holds a squat matches a hand calculation within 0.7 mN·m. Halving the time step and changing the contact settings moves the results less than the limit set in advance.
- **Planted faults are caught.** Tests double a mass, drop a part, reverse a joint, pin the base, weaken a motor, run a wire through a part, cut a trace short and swap the viewer's run. Each has to be noticed. One case is built to fall and does.
- **The balance loop is modelled, not proven.** It uses only what an IMU and the servos would report, with noise, bias and mounting error. Whether a cheap controller keeps up at 100 Hz still has to be shown on the bench.
- **Assumed ranges are assumptions.** Friction, stiffness, gear play and rotor inertia come from data sheets, fits of similar servos or judgment. [experiment.json](experiment.json) gives each one, along with the limits fixed before tuning and nine dated changes since.

Left out: bending of printed parts, wear, heat inside a closed shell, noise, wires pulling on joints, impacts and safety. The printed knee teeth reach 7 MPa on paper against a 9 MPa allowance, without wear or shock.

## Run it again

From the repository root with Python 3.12.

```sh
python3 -m venv .venv && .venv/bin/pip install -r research/full-body/requirements.txt
.venv/bin/python research/full-body/offer.py runs/offer                  # independent sizing and requested poses
.venv/bin/python research/full-body/kibi.py quick runs/quick               # about 2 minutes
.venv/bin/python research/full-body/kibi.py full runs/full                 # about 20 minutes on four cores
.venv/bin/python research/full-body/kibi.py challenge runs/full            # the frozen random cases
.venv/bin/python research/full-body/exports.py runs/full/workshop          # STEP, STL, parts and prices
.venv/bin/python research/full-body/replay.py runs/full runs/full/Kibi-Full-Body.html
.venv/bin/python -m unittest discover -s research/full-body -p "test_*.py" # about 3 minutes
```

With Node, Playwright and ffmpeg installed, `node research/full-body/film.cjs runs/full runs/full/Kibi-Full-Body.html kibi.mp4` makes the video from the same replay.

**From a phone.** Before merging, add the label `full-search` to the pull request. The job takes about 45 minutes. After merging, open [the workflow](https://github.com/CigThePig/Kibi/actions/workflows/full-body.yml) and tap *Run workflow*. The artifact holds the page, video, STEP and STL files, all traces, prices and checksums. A green job means the calculation finished and its checks agree. Read the summary to see which designs passed.

<details>
<summary>What each file does</summary>

| File | Purpose |
| --- | --- |
| `offer.py`, `offering/`, `test_offer.py` | Hina, Microban and MiniLoong research, crank and cup reach, static tipping and tests |
| `experiment.json` | Trials, limits, uncertainty, hard cases and ranking, committed before tuning |
| `frozen.json` | Checksums of everything here that decides a score, committed before the random cases were drawn |
| `frozen-upper.json` | The same for PR 2's files as they stood at that commit, added after a review |
| `design.json`, `candidates.json`, `components.json` | Dimensions, servo choices, and every bought part with mass, price and link |
| `robot.py`, `cad.py`, `mass.py` | Joint frames, solids, and mass and inertia counted from those solids |
| `plant.py`, `host.py`, `trials.py`, `score.py` | Physics, the robot's own controller, one trial, its verdict |
| `kibi.py`, `bench.py`, `summary.py` | The whole run and its report |
| `screen.py`, `costs.py`, `upper.py`, `tune.py`, `step.py` | Paper checks, prices, servo swaps in B2, the search for the stance, one step with the ten-servo legs |
| `clearances.py`, `sweeps.py`, `build_order.py`, `fixtures.py`, `exports.py`, `sections.py` | Fit, assembly order, first-test parts, workshop files, section drawings |
| `first_test.py`, `measurements/` | What the unpowered legs should read, and how to measure it |
| `audit.py`, `test_robot.py`, `test_fit.py` | Second methods and tests |
| `replay.py`, `replay.html`, `replay_check.cjs`, `film.cjs` | The phone page, its browser check and the video |

Angles are in degrees and lengths in millimetres. X points to the robot's right, Y forward and Z up, from the yaw axis at shoulder-pivot height.

</details>

The upper body is PR 2's B2, used unchanged. Supplier drawings were measured, and no supplier CAD is copied here. MuJoCo and CadQuery are Apache-2.0.
