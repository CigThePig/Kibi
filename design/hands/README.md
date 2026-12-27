# Hands

Kibi can wear six hands. They all plug into the same square socket with one screw, and each side can have its own. Nothing here has been printed, built or measured.

![Every hand at the same scale](pictures/hands.png)

## The decision

**Build the hand called `one` first, on the right side.** One 4.4 g servo opens the fingers and springs close them. It opens softly, shows its palm, relaxes, points, and holds a light rod. It weighs 14.8 g more than the mitten.

**Keep the printed hand called `open` as well.** It costs about a dollar and an hour of printing, cannot break down, and answers a question that no simulation can: does an open hand already read as a wave?

**The mitten stays the default** until somebody has held a real hand.

```sh
python engine/character.py build expressive                 # Kibi with two moving hands, everything in runs/character
python engine/character.py build hands.right=one hands.left=relaxed moves.wave_out_deg=25
python engine/character/hand_first.py                       # small parts to print before a whole hand
python engine/character/hand_bench.py                       # the virtual bench, half a minute
```

[What to print first, and how to test it](first-build.md)

## How `one` works

- **Springs close, the servo only opens.** So the grip can never be stronger than the springs, about 0.25 N at a fingertip. A hand without power can be pulled open with 0.2 N, also when its servo is stuck.
- **One servo, two directions.** Forwards it opens every finger and swings the thumb out. Backwards it opens only the index, because a loose drum lets go of the other strings. That is how it points.
- **Fingers follow one curve.** A bent wire inside each finger makes the outer half fold with the inner half. No joint depends on friction or on soft material.
- **The ball of the thumb is soft.** The fingers are too short to reach around a rod, so they press it against a TPU pad. One screw changes a worn pad.
- **It holds without current.** Once closed, the controller stops the pulses. The servo then draws 6 mA and does not heat up.

| Ask for | Servo | Looks like |
| --- | --- | --- |
| `closed`, `grasp` | 0° | Fingers closed. `grasp` is the same with springs around a thing |
| `relax` | 24° | Half open, as a hand hangs |
| `present` | 44° | Almost flat, slowly |
| `open`, `release` | 55° | Flat, thumb out. `release` starts slower, so nothing gets flicked away |
| `point` | −55° | Index out, the rest closed |
| `to 0.3` | 0 to 55° | Anything between closed and open |

Programs ask through [hand_command.py](../../engine/character/hand_command.py). A hand says what it can do, and asking for more is an error with a reason. Every move starts and ends softly and never jumps from where the hand is.

## Compared by the same rules

The [limits](requirements.json) were written down before the first hand was drawn. [candidates.json](candidates.json) holds what went in and [study.json](study.json) every number that came out. `python engine/character/hand_study.py --write` works it out again.

<!-- table: begin -->
| Hand | Known from | More than the mitten | Palm to back | Servo holds with, of rated (worst mix) | Keeps a 14 mm rod with (worst mix) | Blocked | Parts, first hand | Verdict |
|---|---|--:|--:|--:|--:|--:|--:|---|
| **1 mitten** | | | | | | | | |
| mitten | CAD | +0.0 g | 19.8 mm | – | – | 0.0 A | CA$1, CA$1 | the hand to compare with: cannot move |
| **2 no motor, swapped by hand** | | | | | | | | |
| open | CAD | +3.3 g | 10.0 mm | – | – | 0.0 A | CA$1, CA$1 | fails: too wide, does not move |
| relaxed | CAD | +3.3 g | 10.0 mm | – | – | 0.0 A | CA$1, CA$1 | cannot move, passes the rest |
| point | CAD | +3.2 g | 10.0 mm | – | – | 0.0 A | CA$1, CA$1 | cannot move, passes the rest |
| cradle | CAD | +6.0 g | 10.8 mm | – | – | 0.0 A | CA$2, CA$2 | cannot move, passes the rest |
| **3 one servo** | | | | | | | | |
| one | CAD | +15.0 g | 16.2 mm | 55% (86%) | 3.0× (1.5×) | 0.5 A | CA$25, CA$64 | **moves, passes every limit** |
| one, stronger servo | sums | +16.6 g | 14.9 mm | 27% (42%) | 3.0× (1.5×) | 0.6 A | CA$76, CA$114 | **moves, passes every limit** |
| one, servo closes | sums | +15.0 g | 16.2 mm | 69% (111%) | – | 0.5 A | CA$25, CA$64 | fails: servo too weak in the worst mix, one fault makes it hold on |
| one, bending joints | sums | +15.0 g | 16.2 mm | 251% (619%) | 3.0× (1.5×) | 0.5 A | CA$25, CA$64 | fails: servo too weak |
| one, servo in the forearm | lower bound | +15.0 g | 16.2 mm | 55% (86%) | 3.0× (1.5×) | 0.5 A | CA$25, CA$64 | fails: needs another socket, does not fit. The servo is 8.3 mm thick and the forearm has 5 to 6.7 mm beside the socket |
| **4 two servos** | | | | | | | | |
| two | lower bound | +21.0 g | 22.8 mm | 55% (86%) | 3.0× (1.5×) | 1.0 A | CA$41, CA$80 | fails: too heavy, too thick |
| two, stronger servos | lower bound | +24.2 g | 20.2 mm | 27% (42%) | 3.0× (1.5×) | 1.2 A | CA$142, CA$180 | fails: too heavy, too thick |
| **5 every finger by itself** | | | | | | | | |
| five | lower bound | +39.0 g | 22.8 mm | 55% (86%) | 3.0× (1.5×) | 2.5 A | CA$88, CA$127 | fails: too heavy, too thick, does not fit. The servos alone fill 14 cm3, and the whole palm has 10 |
<!-- table: end -->

Costs are for one hand: what goes into it, and what somebody pays who has to buy whole packs for the first one. The torque is a share of what the servo may give **for long**, never of its stall torque. "Worst mix" takes the bad end of every friction, spring and print tolerance at once.

- **Why not let the servo close the hand?** That is what most tendon hands do. Then a hung controller keeps squeezing, and a grip needs current all the time.
- **Why not bending joints?** Strips of TPU 0.8 mm thick, the thinnest we allow, resist more than the springs push. The servo would work at 2.5 times what it may give for long.
- **Why not a second servo?** It would give a thumbs-up and counting. Two of the smallest servos with a data sheet make the palm 22.8 mm thick, and the limit is 19.6. The next forearm could have room for them if it gave up the square socket.
- **Why not the forearm?** Beside the socket there are 5 to 6.7 mm, and the servo is 8.3 mm thick.
- **If the servo turns out too weak**, a KST X06 has twice the torque and steel gears, for about CA$50 more.

## What the virtual bench says

Every prop is loose from start to end. It is never glued on and never moved by hand. Contact, gravity, springs and strings do all the work, and friction runs from 0.3 to 0.8.

RESULTS

![Rest, open, point and a rod being picked up](pictures/moves.png)

## When something breaks

FAILURES

## The one place for the joint between arm and hand

| | |
| --- | --- |
| Origin | The middle of the lower end of the socket, 36.04 mm below the elbow axis. x points to the back of the hand, y to the thumb, z up the arm |
| Peg | 7.9 mm square, 11.8 mm long, in a socket of 8.2 mm that is 12 mm deep |
| Screw | One M2 x 8, self-tapping, from the palm side, 5 mm above the origin |
| Middle of the palm | 18.96 mm below the origin, the same as for the mitten. Both palms stay 150 mm apart when Kibi offers a cup |
| Wires | Three thin ones with a small plug inside the forearm. It has to come apart before the hand does |
| Left hand | The mirror image. Its servo turns the other way, and the command layer takes care of that |

The numbers stand in [hands.json](hands.json) under `interface`, and a test compares them with the drawn forearm. The new hands bring their own forearm shell with a hole for the screwdriver. The mitten's shell has none, so its screw can only be reached with the shell off.

**Off:** back out the M2 screw through the hole in the forearm shell, pull the hand 12 mm down, open the plug. **On:** the same backwards. No servo of the arm is touched.

## Electricity

ELECTRICITY

- One pin of the controller for each hand sends pulses of 900 to 2100 µs, 50 times a second. The bus of the big servos stays as it is.
- 6 V come from the line of the big servos over a fuse of 0.75 A for each hand, with 470 µF next to the board.
- The FS0307 reports nothing. A resistor of 0.47 Ω in the ground lead lets the controller see that a servo is blocked. It then lets go after half a second.
- `supply` stays `null`. Nothing was chosen for good.

## What others have done

Read on 2026-12-27. We took ideas and no files, and nothing was copied.

| Source | What it showed | What we did with it | What changes at 45 mm | Evidence | Licence |
| --- | --- | --- | --- | --- | --- |
| [Yale OpenHand, 2013](https://www.eng.yale.edu/grablab/pubs/Ma_ICRA2013.pdf) | One motor and printed fingers. 400 g, fingers of 69 and 46 mm, 10 N of grip. Fishing line cut into printed plastic until steel pins guided it | PTFE tubes as string guides. Closing needs no equal force in every finger | Its motor alone weighs 126 g. Friction eats a larger share of small forces, so the servo pulls against springs and not against a grip | Built and measured by its authors | Hardware [CC BY-NC 3.0](https://github.com/grablab/openhand-hardware/blob/master/LICENSE.md): ideas only |
| [SDM hand, 2007](https://www.eng.yale.edu/grablab/pubs/dollar_ICRA07.pdf) | Soft joints and one tendon grasp things that are out of place | Looked at bending joints and dropped them | Printed TPU cannot be made thin enough at this size | Built and measured | Paper only |
| [Smit and others, 2012](https://doi.org/10.1682/jrrd.2011.07.0125) | Prosthetic hands that a pull opens and springs close. Bare hands lose 35 to 64 percent of the energy to friction, hooks 11 to 46 | The principle: springs close, the pull opens | The share that friction takes is planned for, not hoped away | Measured on bought devices | Paper only |
| [ALPHA hand, 2015](https://arxiv.org/pdf/1504.01151) | A 120 mm hand for gestures first and grasping second, with joints coupled for the gestures that matter | The order of importance, and the choice of gestures | Two and a half times our length, so there is room for more motors | Designed by its authors for a robot | Paper only |
| [Amazing Hand](https://github.com/pollen-robotics/AmazingHand) | Eight small servos inside a 400 g hand, two for each finger | Rigid links instead of strings inside a finger | Its servos weigh 13 g each. Eight of those are heavier than Kibi's whole arm may be | Built, open files | Software Apache 2.0, mechanics CC BY 4.0 |
| [Aero Hand Open](https://github.com/TetherIA/aero-hand-open) | Seven motors pull 16 joints through strings | How strings share the work between joints | Its motors sit in a forearm that Kibi does not have | Built, open files | Design files CC BY-NC-SA 4.0: ideas only. Software Apache 2.0 |
| [Print-N-Grip, 2024](https://arxiv.org/html/2401.16463v1) | A hand printed from TPU in one piece | Soft pads only where something is touched | Strips get stiffer as they get shorter | Built by its authors | No licence found: ideas only |

Parts: [FS0307 data sheet](https://www.feetechrc.com/Data/feetechrc/upload/file/20220608/6379029528194935652722624.pdf) and [shop](https://www.pololu.com/product/3420), [spring](https://www.mcmaster.com/1942N49/), [KST X06](https://www.hyperflight.co.uk/getfile.asp?code=KST-X06&code2=1). We found no measured friction between printed plastic and fishing line, so the range in `requirements.json` is ours.

## What nobody knows yet

- **Whether prints of this size turn freely.** The bent wires, the 0.2 mm around each pin and the 0.8 mm walls are at the limit of a 0.4 mm nozzle.
- **How the servo behaves.** The maker states neither the friction of its gears nor how it holds its angle under load. The size of its ears and its horn was read off a drawing.
- **How well TPU grips, and how fast springs, strings and pads wear.**
- **Whether people read the gestures.** Only a real hand and real people can say.
- **Safety for children.** The forces are small on purpose, but nothing was checked against a standard. The hands have small parts and tight gaps. Adults only until somebody has done that work.
