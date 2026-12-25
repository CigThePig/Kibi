# The character model

The Kibi from the [concept art](../../design/concept.jpg) as real parts: 17 bought servos, a printed frame, and printed shells that screw or plug on. One drawing feeds the 3D page, the simulation, the servo tests and the print files, so a change shows up in all of them.

**Nothing has been printed, built or measured.** The numbers come from data sheets, weighed drawings and simulation.

```sh
pip install -r engine/requirements.txt           # Python 3.12
python engine/character.py build                     # everything, in runs/character. About two minutes the first time
python engine/character.py list                      # modules, weights and servos
python engine/character.py fit                       # do real parts touch?
python engine/character.py servo --joint elbow       # test one servo, or leave --joint out for all of them
python engine/character.py sim                       # the full trials and hard cases
```

## What `build` writes

| In `runs/character` | What it is |
| --- | --- |
| `Character.html` | The 3D page: take modules off, pull it apart, pose it, watch the moves, read the servo tests. One file, works on a phone and offline |
| `print/` | One STL for each printed part, in a folder for each module, turned the way we suggest to print it. `print.csv` has material, weight and the area that needs support |
| `Kibi.step` | The whole robot with named parts, for any CAD program |
| `sim/Kibi.xml` | MuJoCo model with a position servo at each joint. `python -m mujoco.viewer --mjcf=runs/character/sim/Kibi.xml` opens it |
| `sim/Kibi.urdf` | The same body for ROS, PyBullet or Isaac |
| `shopping.csv`, `parts.csv` | What to buy, and every part with its weight |

## Take off, swap, add

Type a change behind the command to try it once. To keep it, write it into `character` in [configs.json](../../design/configs.json).

| To | Write |
| --- | --- |
| Leave modules out | `without=bow,ears` |
| Swap a servo | `servos.elbow=SC09`. STS3032 and SC09 are drawn so far. The cheaper SC09 fits at `neck`, `shoulder_roll`, `elbow`, `knee` and `ankle_pitch`. At the other joints it still bumps into a neighbour |
| Print the eyes instead of using screens | `eyes=printed` |
| Put it on a stand without legs | `legs=stand` |
| Change how far a joint may turn | `limits.elbow=[0,100]` |
| Go back to plain blocks | `body=blocks`, with `workbench.py` |

A part of your own goes into the `add` list. This one weighs 12 g, sits on the back and is printed:

```json
"add": [{"name": "backpack", "link": "torso", "box": [40, 14, 45], "at": [0, -40, -30], "mass_g": 12, "print": true}]
```

`link` is the part of the body it moves with, such as `head`, `torso`, `right_upper`, `right_forearm` or `left_foot`. `at` counts from that link's joint in mm, with x to Kibi's right, y forward and z up. The shape is a `box`, a `cylinder` as diameter and height, a `ball`, or a STEP `file` inside `design/`. `build` tells you when something you added or swapped shares space with another part.

An added part gets weighed, collides in the simulation and shows up in the page and the files.

A new kind of servo needs its case, tabs and horn in [character.json](../../design/character.json) and its torque and price in [parts.json](../../design/parts.json).

## How it goes together

- **One joint for every limb.** The servo sits in a printed cradle and hangs on its tabs. The next part is a fork: four M2 screws on the horn, and an M3 screw with a brass spacer on the other side.
- **The frame carries, the shells only cover.** Every shell comes off with one or two screws, without touching a servo. Frame in PETG, shells in PLA.
- **Heavy things low.** The battery sits in the pelvis, the boards in the chest.

## Where it differs from the art

![The concept art on the left, the drawn body on the right](../../design/concept-and-model.jpg)

- **Wider and deeper hips, longer feet.** Six servos sit around the hips, and the feet keep it from tipping.
- **Visible servo joints.** Knees, elbows and ankles are boxes instead of slim hinges.
- **A flat face in profile.** The art has a nose and a rounder mouth and chin. From the front they are only drawn on.
- **Plainer hair and bow.** No separate strands in the fringe, no flick at the back, and a smaller bow from the side.
- **A straight edge at the hips.** The black bodysuit ends above the hip servos instead of curving around the legs. The chest and back are flatter too.
- **Arms hang 24° out** instead of about 17°, and the hands are mittens without moving fingers.
- **The wave leans 15° outward**, because the ears stick out. **The cup is held between hands 150 mm apart**, because the hips are in the way of a narrower hold.

## Check these before you print

Measure one real servo first. These come from a photo, a guess or a drawing that leaves them out:

- where the STS3032's lead leaves its case, how far its screw holes sit from the middle, and the mass of its horn
- the size and holes of the SC09's disc horn
- the size of the battery, the mounting holes of the 1.47 inch screens, and the size of the servo bus board
- 18 g for all wiring. The cables themselves are not drawn

A good first print is one elbow: the upper arm, the forearm and one servo.

## The files here

| File | Does |
| --- | --- |
| [kit.py](kit.py), [bay.py](bay.py) | Shapes, and the servo cradle with its fork |
| [limbs.py](limbs.py), [trunk.py](trunk.py), [layout.py](layout.py) | Arms and legs, torso and head, and which modules there are |
| [body.py](body.py) | Turns the drawing into a robot for the simulator, with collision outlines around the real parts |
| [fitting.py](fitting.py) | Overlaps at rest, over every joint's travel and during the moves |
| [servos.py](servos.py) | Slow sweep, 10° step, full speed and heaviest pose for each servo, with a clamped torso |
| [files.py](files.py), [show.py](show.py) | Print, CAD and simulator files, and the 3D page |
