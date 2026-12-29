# The engine

Tools to propose, model, simulate and compare Kibis of any size. The current designs are in [design](../design/). The old 25 cm study in [reference](../reference/kibi-25cm/) is the known answer that shows whether the engine still works.

```sh
pip install -r engine/requirements.txt       # Python 3.12
python engine/workbench.py linked six        # from an idea to a report, about a minute for each body
python engine/tests.py                       # every test, about 5 minutes on four cores, 10 the first time
python engine/character.py build                 # the drawn character: 3D page, print files, STEP, simulator files
python engine/benchmark.py                   # does the 25 cm study still come out the same?
```

## What it can do

| To | Use | Works for |
| --- | --- | --- |
| Rule out weak servos, short arms, tipping and tight spots in a second | [sizing/size.py](sizing/size.py) | any configuration |
| Get the angle, load and size a drive needs at each joint | `size.py NAME --needs` | any configuration |
| Search many combinations | `size.py NAME --grid KEY=A/B/C` | any configuration |
| Make a 3D model of a body from its configuration | [blocks.py](whole-body/blocks.py), plain blocks with real masses | any configuration |
| Simulate it standing free in MuJoCo, with servo limits, play, delay and a sagging supply | [plant.py](whole-body/plant.py), [host.py](whole-body/host.py) | any configuration |
| Score trials and hard cases, and say when evidence is missing | [score.py](whole-body/score.py), [trials.json](../design/trials.json) | any configuration |
| Measure the gap between arms, head and body, also between two frames | [clear.py](whole-body/clear.py), [gaps.py](shoulder/gaps.py) | any configuration |
| Weigh and load a model a second way | [audit.py](whole-body/audit.py) | any configuration |
| Work out what the supply has to give, and whether a named one can | [power.py](whole-body/power.py), [power.json](../design/power.json) | any configuration |
| Look at the result, also on a phone and offline | [replay.py](whole-body/replay.py) | any configuration |
| Export STEP files | `workbench.py NAME --step` | any configuration |
| Fit a servo's delay, zero and play from a recording, then predict another motion | [calibrate.py](calibration/calibrate.py) | any joint |
| Compare shoulder drives in detail, with gears, cables and assembly order | [compare.py](shoulder/compare.py) | the 25 cm shoulders, for now |
| Search head shape against timing while the arm is up | [optimize.py](head-turn/optimize.py) | a straight arm of up to 150 mm, with the head sizes of a 35 cm body |
| Draw a whole body with real parts, take modules off, swap servos, test each servo, and write print, CAD and simulator files | [character.py](character.py), explained in [character](character/) | the character with ten-servo legs or on a stand, with STS3032 and SC09 servos |
| Compare hands, put one on a virtual bench with strings, springs and loose props, and play it back | [hand_study.py](character/hand_study.py), [hand_bench.py](character/hand_bench.py), [hand_page.py](character/hand_page.py), explained in [hands](../design/hands/) | the hands of the character |
| Compare arm joints, put a geared arm with a turning wrist on a virtual bench, play scenes on the whole body, check its screws and wires, and see where its palm gets to | [arm_study.py](character/arm_study.py), [arm_bench.py](character/arm_bench.py), [arm_scenes.py](character/arm_scenes.py), [arm_access.py](character/arm_access.py), [arm_leads.py](character/arm_leads.py), [arm_reach.py](character/arm_reach.py), [arm_page.py](character/arm_page.py), explained in [arms](../design/arms/) | the arms of the character |
| Compare legs, draw legs with cranks and rods, play a dip, one foot or a step on the whole body, and check their screws, wires and strength | [leg_study.py](character/leg_study.py), [leg_moves.py](character/leg_moves.py), [leg_report.py](character/leg_report.py), [leg_access.py](character/leg_access.py), [leg_leads.py](character/leg_leads.py), [leg_loads.py](character/leg_loads.py), [leg_page.py](character/leg_page.py), explained in [legs](../design/legs/) | the ten-servo legs of the character |
| Draw real leg parts, check their fit, and write print files and a parts list | [cad.py](whole-body/cad.py), [clearances.py](whole-body/clearances.py), [exports.py](whole-body/exports.py) | the 25 cm legs, for now |

A body with `"body": "drawn"` in [configs.json](../design/configs.json) goes through the same sizing, trials and scoring as the bodies made of blocks.

## Mistakes that must not come back

Each of these happened once, or nearly did. A test puts it back on purpose and has to notice.

| Mistake | Test |
| --- | --- |
| A joint turns the wrong way or about the wrong axis | `test_blocks` Faults, `test_robot` SecondOpinion, `test_checks` Joints |
| A mass is missing, doubled or in the wrong place | `test_robot` SecondOpinion |
| Something invisible holds Kibi up | `test_robot` SecondOpinion |
| A collision between two frames goes unseen | `test_model` ContinuousBounds, `test_checks` BetweenSamples, `test_fit` Fit |
| The physics engine reports a wrong distance | `test_blocks` Gaps, `test_checks` Engines |
| A run is cut short, blows up or misses data, and still counts as a pass | `test_robot` Evidence, `test_checks` Verdicts |
| A verdict depends on the time step | `test_robot` Ranking |
| A verdict depends on how a processor rounds, or a real change is waved through as rounding | `test_robot` Published |
| The unseen trial shapes the choice | `test_model` Motion, `test_pipeline` OtherRuns, `test_checks` Reserve |
| The page shows one design's motion under another's name | `test_robot` Page, [replay_check.cjs](whole-body/replay_check.cjs) |
| Parts float, overlap or cannot be put together | `test_solids` Fit, `test_fit` Fit and Assembly |
| Only one end of a guess is tried, or a joint limit is ignored | `test_size` Certainty |
| Two tools disagree about the same body | `test_blocks` Bodies and Faults, `test_character` ServoBench, [show_check.cjs](character/show_check.cjs) |
| A part that was left out still weighs something, or an added one weighs nothing | `test_character` Modules |
| Drawn parts overlap, or the simulator sees a smaller body than the drawn one, or lets fingers pass through things | `test_character` Fit and Outlines, `test_hands` Exports |
| A print file has a hole, loose pieces or a wall that is too thin | `test_character` Files |
| A body is put together from parts drawn for another configuration, so the result depends on what was built before | `test_character` History |
| One side is left out because it should mirror the other, or two joints meet only when both move, or a thin part slips between two looks | `test_character` Fit, ServoBench and Page, `test_hands` Fit |
| A tolerance hides a real overlap, a pose is skipped, or a mesh is further from the drawing than the gap it should prove | `test_character` Fit |
| A part with an odd name breaks a file, or a body without a battery cannot be drawn | `test_character` Names, Battery |
| CAD, print files, simulators and page list other parts or weigh them differently | `test_character` Files and Agreement, [agree.py](character/agree.py) |
| A thumb sits on the wrong side, a hand hangs in the wrong place, or its servo turns the wrong way | `test_hands` Sides and Interface |
| A hand that was taken off still weighs something or draws current, or a swapped one comes from the cache | `test_hands` History and Choice |
| A hand seems to hold something that is glued, still supported, or only touched by the palm, or a run that broke off counts | `test_hands` Bench |
| A hand that never moves or never touches passes, because it is compared with where it is and not with where it was asked to be | `test_hands` Bench |
| Strings, springs or stops are missing, and the hand still looks fine | `test_hands` Sums, Bench and Exports |
| A wrist turns about the wrong axis, a gear turns the wrong way, or the palm is not where the command layer thinks | `test_arms` Axes and Gears |
| A gear ratio, the losses of a gear or a spring is left out, and the motor looks stronger than it is | `test_arms` Gears |
| An arm that was swapped leaves parts, weight or current behind, or a wrist servo is missing from one of the files | `test_arms` Choice and Exports |
| A screw that no screwdriver reaches or that holds on to nothing, or a wire that is too short for one pose or rubs | `test_arms` Fit, [arm_access.py](character/arm_access.py), [arm_leads.py](character/arm_leads.py) |
| A post or a stop is drawn but not joined to its part, so it silently disappears | `test_arms` Fit |
| A rod seems to be carried while the wrist turns, but it has no weight or is glued | `test_arms` Rod |
| A result in the text is better than the one in the file, or the gesture nobody tuned on disappears | `test_arms` Results, [arm_report.py](character/arm_report.py) |
| A rod is mounted the wrong way, has the wrong length or comes near its dead centre, and the joint still seems to follow | `test_rods`, `test_legs` Geometry and Exports |
| A servo is asked for a joint angle and turns its crank by that angle | `test_legs` Command |
| A crank or rod weighs twice, or not at all | `test_legs` Sums |
| A foot that never left the floor counts as a step, or a hidden hold carries Kibi | `test_legs` Balance |
| A better mechanism is mistaken for better settings, or a number in the text is better than the one in the file | `test_legs` Results, [leg_tune.py](character/leg_tune.py) |
| A program can ask for a pose in which two parts of the legs meet | `test_legs` Crossed |
| A leg cannot be put together, because a screw or a shaft is covered | `test_legs` Together, [leg_access.py](character/leg_access.py) |
| A supply is too small and nobody says so, or it is sized for parts that were left out or by a trial that broke off | `test_power` |
| A body fails and the command still ends as if all was well | `test_blocks` Workbench |
| The same trial ends differently in another process, or a pass that hangs on half a percent of weight looks like a margin | `test_blocks` Repeats and Workbench |

Run one group with `python engine/tests.py Certainty`.

## What GitHub checks

| Workflow | On a pull request | Longer, by hand or with a label |
| --- | --- | --- |
| [tests](../.github/workflows/tests.yml) | every test | |
| [character](../.github/workflows/character.yml) | the character as drawn, once changed, once with moving hands, once with geared arms and once with rod legs: files, pages in a browser, fit, required trials, power | `full-character`: every hard case, and the trials on a real supply. Also after a merge |
| [try](../.github/workflows/try.yml) | three bodies made of blocks | any idea you type in |
| [benchmark](../.github/workflows/benchmark.yml) | a part of the 25 cm study | `full-search`: all of it |

## Changing the engine

1. Add a test that fails without the change.
2. Run `tests.py`, then `benchmark.py`. If a published number moves, find out why before going on.
3. Limits and trials are data. Change them in [trials.json](../design/trials.json), before tuning a design and never to rescue one.
