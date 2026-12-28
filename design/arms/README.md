# Arms

A shoulder, an elbow and a turning wrist drawn for Kibi, with bought servos as motors and nothing else of the joint bought. **Nothing here has been printed, built or measured.** Every number is from the CAD, a data sheet, a sum or a simulation, and says which.

![The old arm and the new one at the same scale](pictures/compare.png)

## The decision

**Build the elbow first, on the right side.** It has the same gears, bearings and spring as the shoulder and works about a third as hard. If a printed gear pair cannot do the elbow, it cannot do the shoulder either, and we find that out with one servo.

**`articulate` is the name of the body with the new arms.** `character` and `expressive` stay as they are, and stay the default until somebody has held a real joint.

```sh
python engine/character.py build articulate                                  # Kibi with two new arms, everything in runs/character
python engine/character.py build expressive arms.right=geared wrists.right=turn shoulder_span_mm=89.6 moves.palms_mm=160   # one new arm, one old one
python engine/character/arm_page.py                                           # a page that plays everything below, for a phone too: runs/arms/Arm.html
python engine/character/arm_first.py                                          # the small parts to print first
```

[What to print first, and how to test it](first-build.md)

## What the new arm can do that the old one cannot

![Rest, greeting, pointing, palm up, a rod, and back to rest](pictures/scenes.png)

- **It turns its palm.** 90° to both sides, by a servo of its own, without moving the shoulder or the elbow. Palm up, palm down, thumb up and palm to a person are four different gestures now.
- **It hangs closer.** 15° from the body instead of 24°. The concept art shows 17°.
- **It is slimmer where it shows.** The shoulder is 29 mm deep instead of 42, the elbow 24 mm wide instead of 42.
- **It weighs about the same** as the arm of `expressive`, and shoulder and palm stay where they were.

It does **not** grip better. That is still the hand, and the hand is unchanged.

## How it works

![Both servos side by side, the gears, the springs, and a cut through each joint](pictures/inside.png)

**Both servos lie side by side in the upper arm.** In the old arm each servo sits *in* its joint, so every joint is as wide as a servo and its fork. Here the joints hold only gears and two small ball bearings, and the servos fill the part of the arm that is thick anyway.

**Shoulder.** The pitch servo stays in the chest and turns a yoke. The arm hangs in the yoke on one M3 screw. A gear on the yoke stands still, and the gear of the roll servo climbs around it, so the arm swings itself out. The ring is less than half a circle: it slips in from the side and comes off with three screws.

**Elbow.** The same pair of gears, the other way round. The gear of the servo stands still in the upper arm and the ring turns the forearm. One printed part number for all eight gears of a robot, apart from how they are turned on the horn.

**A spring takes the play away.** Printed bevel gears have play, about 0.9° here, and with the play of the servo a hand would wobble. One soft torsion spring sits *inside* the gears of each hinge and pushes the same way as the weight of a hanging arm. The teeth then always touch on the same side. It costs the servo little, because it is far too weak to lift anything.

**Wrist.** The hand plugs into a cup that turns in two flat ball bearings, with the same square socket and the same screw as before. A 4.4 g servo beside it turns the cup through two spur gears, 18 to 12 teeth, so its 120° become 180°. A lug on the cup meets a wedge at 93°. The lead of the hand lies in a U that rolls along the forearm. It never pulls or twists.

**Without the servo the wrist clicks.** The same forearm takes a printed pawl instead, and the hand can be set by hand every 30°.

![Everything pulled apart](pictures/exploded.png)

## Range, and what ends it

![Every joint at both ends of its travel](pictures/range.png)

| Joint | Asked for | Free in the CAD | What stops it |
| --- | --- | --- | --- |
| Shoulder, forward | −60 to 110° | −107 to 115° | **No stop of its own**, as in the old arm. The hair comes first. Only the servo's own limit guards it |
| Shoulder, outward | 9 to 110° | 7.5 to 121° | Inward the forearm meets the hip, outward the gear meets the yoke |
| Elbow | 0 to 118° | −2.2 to 120.7° | A lug on the forearm behind straight, the shells when bent |
| Wrist | −90 to 90° | −93 to 93° | A lug on the cup and two wedges |

The old arm turns −60 to 110°, 17 to 110° and 0 to 115°, and has no wrist. `fit articulate` turns every joint through its whole travel and proves each step in between, not just the ends.

## Wires

![The way of the wires, with the shells off](pictures/wires.png)

Five thin wires pass the shoulder: two for power, one for the servo bus and one pulse each for hand and wrist. Each crossing is one free loop between two holes. `arm_leads.py` bends a wire of the right length through every pose and checks it against the parts.

| Crossing | Free wire | Holes are apart | Sharpest bend |
| --- | --: | --: | --: |
| Chest to yoke | 47.5 mm | 20 to 34 mm | 3.2 mm |
| Yoke to upper arm, across the axis | 14 mm | 12.5 to 13.3 mm | 4.6 mm |
| Upper arm to forearm | 43 mm | 21 to 31 mm | 3.3 mm |
| Wrist | 51.9 mm | always the same | 3.05 mm |

The loops behind shoulder and elbow stand out by 1 to 2 cm and can be seen from behind. A soft wire may lie differently than this drawing, so the first real arm has to show that nothing catches.

## Compared by the same rules

[requirements.json](requirements.json) was written before anything was drawn. [candidates.json](candidates.json) holds every idea with its sources, [parts.json](parts.json) every price and strength, and [study.json](study.json) what came out. `python engine/character/arm_study.py --write` works it out again. An idea first has to pass every limit. Only then are the rest compared, and no score adds millimetres to dollars.

<!-- joints: begin -->
<!-- joints: end -->

"Known from" says how far an idea went. *CAD* is drawn part by part, *sums* has its lengths and loads worked out, and a *lower bound* is what it needs at least. "Nobody beats it" means that no other idea is as good or better in every column.

- **Why not a differential in the shoulder?** Two motors in the chest that share both directions would be the prettiest answer. There is no room for a second servo in the chest: it runs into the bus board, the regulator, the battery and the cup of the neck.
- **Why not strings?** A string elbow is a real rival: 5 g lighter in the forearm, no play, silent. But knots creep, a string has to be tightened again, and when it breaks the forearm drops. With gears that need no tuning on the table, it is the second choice and not the first.
- **Why not the cheaper SC09 in the elbow?** It saves about CA$45 an arm. Its horn is plastic and it reports its angle with a potentiometer. It fits the same case, so it can be tried later without a new drawing.
- **Why not a gear motor in the wrist?** The smallest one with an encoder is longer than the forearm has room for next to the socket.

<!-- arms: begin -->
<!-- arms: end -->

One arm is what goes into it. "First arm, whole packs" is what somebody pays who has none of it yet.

## What the simulations say

**Six scenes, written down before the arm was drawn.** Every angle goes through the command layer to motors with play, friction, delay and a real supply, on the whole robot on its feet. Gates in brackets.

SCENES

**A gesture that nothing was tuned on.** HELD

**A loose rod in the real fingers.** The arm has its motors, the hand its strings and springs, and the rod only friction and gravity.

GRIP

![What does not work](pictures/failures.png)

**The 18 standing, greeting and pushing trials of every Kibi.**

TRIALS

## When something breaks

FAULTS

The command layer, [arm_command.py](../../engine/character/arm_command.py), finds the first four by itself. It asks 50 times a second where each joint is, and lets go of an arm that runs the wrong way, stands still against something or stops answering. It then refuses every new move until somebody clears the fault. The wrist servo cannot report its angle, so only its current tells that it is blocked.

## What it needs from the electronics

| | |
| --- | --- |
| Servo bus | Nothing new. Six STS3032, as before |
| Wrist servo | One more pulse pin per side, 900 to 2100 µs, and one current shunt, the same as for the hand |
| At power-on | The wrist cannot say where it is. It gets no pulse before the first request, and then the one for its middle. Turn the hand there by hand first, or it jumps |
| Supply | POWER |

## What we do not know

- **Printed gears.** Play, strength and wear are assumed. We found no source that measured the play of a printed module 1.2 bevel gear. The first test measures exactly that.
- **The shoulder has little to spare.** Its roll servo holds the worst pose with 60% of what it may give for long, exactly at our limit, and with 93% in the worst mix. That is the price of moving the arm's weight 3 cm... 
- **The spring** has to be wound or ordered to size. Its force is worked out, not measured.
- **Two servos lose their ears.** The STS3032 has four plastic ears that are in the way. They are cut off flush, which ends any warranty.
- **How wires age** in 47 mm loops.
- **How it reads to a person.** The simulation says that the palm faces somebody, not that they feel greeted.
