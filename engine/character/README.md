# The character model

The Kibi from the [concept art](../../design/concept.jpg) as real parts: 17 bought servos, a printed frame, and printed shells that screw or plug on. One drawing feeds the 3D page, the simulation, the servo tests and the print files, so a change shows up in all of them.

**Nothing has been printed, built or measured.** The numbers come from data sheets, weighed drawings and simulation.

```sh
pip install -r engine/requirements.txt           # Python 3.12
python engine/character.py build                     # everything, in runs/character. About two minutes the first time
python engine/character.py list                      # modules, weights and servos
python engine/character.py fit                       # do real parts touch? About 90 seconds
python engine/character.py power supply=D36V50F6     # what the supply has to give, and whether this one can
python engine/character.py servo --joint elbow       # test one servo, or leave --joint out for all of them
python engine/character.py sim                       # the full trials and hard cases
```

## What `build` writes

| In `runs/character` | What it is |
| --- | --- |
| `Character.html` | The 3D page: take modules off, pull it apart, pose it, watch the moves, read the servo tests. One file, works on a phone and offline |
| `print/` | One STL for each printed part, in a folder for each module, turned the way we suggest to print it. `print.csv` has material, weight, the area that needs support and how much of it is on the outside |
| `Kibi.step` | The whole robot with named parts, for any CAD program |
| `sim/Kibi.xml` | MuJoCo model with a position servo at each joint. Limbs stop each other as in the trials. `python -m mujoco.viewer --mjcf=runs/character/sim/Kibi.xml` opens it |
| `sim/Kibi.urdf` | The same body for ROS, PyBullet or Isaac |
| `shopping.csv`, `parts.csv` | What to buy, and every part with its weight |

At the end `build` reads all of these back and compares them part by part and link by link. [agree.py](agree.py) does the same for a folder you already have.

## Take off, swap, add

Type a change behind the command to try it once. To keep it, write it into `character` in [configs.json](../../design/configs.json).

| To | Write |
| --- | --- |
| Leave modules out | `without=bow,ears` |
| Swap a servo | `servos.elbow=SC09`. STS3032 and SC09 are drawn so far. The cheaper SC09 fits at `neck`, `shoulder_roll`, `elbow`, `knee` and `ankle_pitch`. At the other joints it still bumps into a neighbour |
| Print the eyes instead of using screens | `eyes=printed` |
| Swap a hand | `hands=one`, or each side for itself: `hands.right=one hands.left=relaxed`. There are `mitten`, `one`, `open`, `relaxed`, `point` and `cradle`, [compared here](../../design/hands/). `one` has a servo and moves its fingers. With any hand but the mitten also write `moves.wave_out_deg=25`, or its thumb passes too close to the head. `expressive` instead of `character` is the body with `one` on both sides and everything set for it |
| Swap an arm | `arms=geared wrists=turn` for both sides, or each side for itself: `arms.right=geared wrists.right=turn`. `fork` is the arm drawn first, `geared` the slimmer one [explained here](../../design/arms/). Its wrist turns with a servo (`turn`) or stays where you click it, every 30° (`wrists=30`). It needs `shoulder_span_mm=89.6 moves.palms_mm=160`. `articulate` instead of `character` is the body with two of them. What does not go together is refused with a reason |
| Swap the legs | `poised` instead of `character`. It is the body of `articulate` on legs whose servos stand beside the joints, slimmer and [explained here](../../design/legs/). For another body copy its lines `leg_drive`, `limits` and `control`: these legs turn less far at the hip and further at the ankle, and a body that asks for more is refused |
| Put it on a stand without legs | `legs=stand`, and `stand_mm=[160,120]` for its length and width |
| Change the length of the arms | `arm_mm=120`, from shoulder to palm. Upper arm and forearm get half each. The elbow servo and the hand need 55 mm, so below 110 only the upper arm gets shorter |
| Change how far a joint may turn | `limits.elbow=[0,100]` |
| Name a supply and a battery | `supply=D36V50F6 battery_cells=3`. The ones we know are in [power.json](../../design/power.json) |
| Leave out the battery, for a Kibi on a cable | `battery_g=0` |
| Go back to plain blocks | `body=blocks`, with `workbench.py` |

A part of your own goes into the `add` list. This one weighs 12 g, sits on the back and is printed:

```json
"add": [{"name": "backpack", "link": "torso", "box": [40, 14, 45], "at": [0, -40.2, -30], "mass_g": 12, "print": true}]
```

`link` is the part of the body it moves with, such as `head`, `torso`, `right_upper`, `right_forearm` or `left_foot`. `at` counts from that link's joint in mm, with x to Kibi's right, y forward and z up. The shape is a `box`, a `cylinder` as diameter and height, a `ball`, or a STEP `file` inside `design/`, of which every solid is used. The name takes plain letters, digits and signs. `mass_g` is what the finished part weighs. Leave it out, and a printed part is weighed as solid plastic. `build` tells you when something you added or swapped shares space with another part.

An added part gets weighed, collides in the simulation and shows up in the page and the files. Only one that ends level with the sole of a foot gets no floor contact in the trials, so it adds no support there. It may sit on one side only. Then `servo` tests the joints of both sides that carry it. If it needs power, add `"power_w": 2`, and `power` counts it.

A new kind of servo needs its case, tabs and horn in [character.json](../../design/character.json) and its torque and price in [parts.json](../../design/parts.json).

## What `fit` proves, and what it doesn't

| | How | What it means |
| --- | --- | --- |
| **One joint at a time**, left and right each for itself, both hips together and one hip alone | Between two poses, the check works out how far a part can have travelled at most. It halves the step until the gap that has to stay is certain in between too | Proved for the drawn shapes: nothing in between was missed, neither a hit nor a gap that is too small. Parts that touch on purpose, such as a horn on its servo, leave no gap to reason with. They are looked at every 0.5 mm of travel |
| **Moves asked for, and moves simulated** | The same, along the whole path, with every pose that was planned or recorded (one per 1 or 2 ms). A simulation that broke off counts as a failure | Proved for these paths, not for others |
| **Several joints at once** | 200 poses spread over all joints, half of them at the stops | **Sampled.** A pose in between can still collide |

The parts are compared as fine meshes, at most 0.015 mm from the drawn surface. A gap is always given 0.03 mm smaller than the meshes show it, because two of them can be off. For the same reason only an overlap deeper than 0.03 mm counts as one.

Some links can meet when several joints move at once, such as a forearm and a thigh. These pairs are listed in [trials.json](../../design/trials.json) under `clearance`, and whatever moves Kibi has to keep them apart. Any other pair that meets is an error.

Parts of neighbouring links have to stay 0.2 mm apart. Next to a joint's own axis, where one part runs on another, 0.05 mm is enough. A print is less exact than that, so these gaps show that the drawing is right, not that the first print will fit.

## How it goes together

- **One joint for every limb.** The servo sits in a printed cradle and hangs on its tabs. The next part is a fork: four M2 screws on the horn, and an M3 screw with a brass spacer on the other side.
- **The frame carries, the shells only cover.** Every shell comes off with one or two screws, without touching a servo. Frame in PETG, shells in PLA.
- **Heavy things low.** The battery sits in the pelvis, the boards in the chest.

## Where it differs from the art

![The concept art on the left, the drawn body on the right](../../design/concept-and-model.jpg)

The head follows its own sheet with eight views, at the same scale. Where the views of the sheet disagree, the front view wins.

![Six views of the head sheet above, the drawn head from the same sides below](../../design/head-and-model.jpg)

- **Wider and deeper hips, longer feet.** Six servos sit around the hips, and the feet keep it from tipping. With the [rod legs](../../design/legs/) the hips come down from 95 to 82 mm. In the art they have 79.
- **Visible servo joints.** Knees, elbows and ankles are boxes instead of slim hinges.
- **Flat screens for eyes.** They sit up to 5 mm behind the curve of the face, so from the side you see less of them than in the sheet.
- **Strands are grooves 1 mm deep.** The model shows the bottom of each groove painted dark, like the lines in the sheet. Without paint they only show in light from the side. The shine on the hair is left out.
- **An opening under the chin.** The neck servo reaches through it, and the black neck is shorter than in the sheet.
- **A straight edge at the hips.** The black bodysuit ends above the hip servos instead of curving around the legs. The chest and back are flatter too.
- **Arms hang 24° out** instead of about 17°, or 16° with the [geared arms](../../design/arms/), and the hands are mittens unless you [swap them](../../design/hands/).
- **The wave leans 15° outward**, because the ears stick out. **The cup is held between hands 150 mm apart**, because the hips are in the way of a narrower hold.

## Check these before you print

Measure one real servo first. These come from a photo, a guess or a drawing that leaves them out:

- where the STS3032's lead leaves its case, how far its screw holes sit from the middle, and the mass of its horn
- the size and holes of the SC09's disc horn
- the size of the battery, the mounting holes of the 1.47 inch screens, and the size of the servo bus board
- 18 g for all wiring. The cables themselves are not drawn

A good first print is one elbow: the upper arm, the forearm and one servo. For a hand, start with [these small parts](../../design/hands/first-build.md), for the geared arm with [these](../../design/arms/first-build.md), for the legs with rods with [these](../../design/legs/first-build.md).

## The files here

| File | Does |
| --- | --- |
| [kit.py](kit.py), [bay.py](bay.py) | Shapes, and the servo cradle with its fork |
| [limbs.py](limbs.py), [trunk.py](trunk.py), [layout.py](layout.py) | Arms and legs, the torso, and which modules there are |
| [head.py](head.py), [smooth.py](smooth.py) | The head. Its outlines stand in tables at the top, as heights and widths in mm, so a rounder cheek or a longer fringe is a change of numbers |
| [body.py](body.py) | Turns the drawing into a robot for the simulator, with collision outlines around the real parts |
| [fitting.py](fitting.py), [moving.py](moving.py) | Overlaps at rest, over every joint's travel, during the moves and with several joints at once |
| [draw.py](draw.py), [extras.py](extras.py) | Draws one group of parts for the cache, from a list of everything its shape depends on. Parts you add yourself |
| [hands.py](hands.py), [mechanism.py](mechanism.py), [digits.py](digits.py) | The hands besides the mitten, the forces in the one that moves, and how its joints follow its servo |
| [hand_command.py](hand_command.py) | What a program can ask of a hand, with its limits and its calibration |
| [hand_bench.py](hand_bench.py), [tendons.py](tendons.py), [hand_page.py](hand_page.py) | One hand on a virtual bench, with strings, springs and loose props, and a page that plays it back |
| [hand_study.py](hand_study.py), [hand_first.py](hand_first.py), [hand_pictures.py](hand_pictures.py) | The comparison of the hands, small parts to print first, and the pictures |
| [geared.py](geared.py), [gears.py](gears.py) | The arm with geared joints and a turning wrist, and the teeth of its gears |
| [arm_command.py](arm_command.py) | What a program can ask of an arm, with limits, calibration and faults |
| [arm_bench.py](arm_bench.py), [arm_scenes.py](arm_scenes.py), [arm_reach.py](arm_reach.py) | One arm on a virtual bench with loose props and planted faults, gestures of the whole body, and where the palm gets to |
| [arm_access.py](arm_access.py), [arm_leads.py](arm_leads.py) | Whether a screwdriver reaches every screw in order and every screw holds on to something, and whether the wires reach past every joint without touching anything |
| [arm_study.py](arm_study.py), [arm_first.py](arm_first.py), [arm_page.py](arm_page.py), [arm_pictures.py](arm_pictures.py), [arm_report.py](arm_report.py) | The comparison of the joints, small parts to print first, a page that plays everything, the pictures, and the tables of the guide |
| [rodleg.py](rodleg.py), [legplan.py](legplan.py), [rods.py](../whole-body/rods.py) | The legs with cranks and rods, all their lengths, and the true curve of a rod |
| [leg_command.py](leg_command.py), [leg_moves.py](leg_moves.py) | What a program can ask of a leg, with limits and calibration, and moves of the whole body: a dip, one foot, one step |
| [leg_study.py](leg_study.py), [leg_eight.py](leg_eight.py), [leg_tune.py](leg_tune.py), [leg_stance.py](leg_stance.py) | The comparison of the legs, the one with eight servos, the same search for settings on old and new legs, and other hip and shoe sizes |
| [leg_loads.py](leg_loads.py), [leg_paper.py](leg_paper.py), [leg_access.py](leg_access.py), [leg_leads.py](leg_leads.py) | Strength, pushes and warmth on paper, every screw and every way in, and the wires |
| [leg_report.py](leg_report.py), [leg_page.py](leg_page.py), [leg_pictures.py](leg_pictures.py), [leg_first.py](leg_first.py) | Tasks, unseen conditions and faults with the tables of the guide, a page that plays them, the pictures, and small parts to print first |
| [servos.py](servos.py) | Slow sweep, 10° step, full speed and heaviest pose for each servo, with a clamped torso |
| [files.py](files.py), [show.py](show.py), [agree.py](agree.py) | Print, CAD and simulator files, the 3D page, and whether they agree |
| [demo.py](demo.py) | The 3D page with big buttons for guests, playing the best of the simulated moves |
