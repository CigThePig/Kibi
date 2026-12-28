# Arms

A shoulder, an elbow and a turning wrist drawn for Kibi, with bought servos only as motors. Gears, frames and covers are printed, bearings, screws and spring wire are bought. **Nothing here has been printed, built or measured.** Every number is from the CAD, a data sheet, a sum or a simulation, and says which.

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

## On one page

<!-- overview: begin -->
| | `character` | `expressive` | `articulate` |
| --- | --: | --: | --: |
| Shoulder, front to back | 42 mm | 42 mm | 33 mm |
| Elbow, width | 42 mm | 42 mm | 24 mm |
| Forearm | 35 × 28 mm | 35 × 28 mm | 28 × 28 mm |
| Arm hangs out by | 24° | 24° | 16° |
| Joints that move, each arm | 3 | 3 | 4, with the wrist |
| Weight of one arm with its hand | 101 g | 116 g | 115 g |
| Whole Kibi | 1101 g | 1131 g | 1128 g |
| Parts for one arm, without the hand | CA$183 | CA$183 | CA$231 |
| Parts for both arms | CA$367 | CA$367 | CA$461 |
| Shoulder holds the arm level with, of rated (worst mix) | 40% (56%) | 51% (70%) | 60% (93%) |
| Space the palm gets to | 1.6 l | 1.5 l | 2.0 l |
| Ways the palm can face there | 5% | 5% | 27% |
| Scenes passed | 1 of 6 | 1 of 6 | 6 of 6 |
| Required trials | 18 of 18 | 18 of 18 | 18 of 18 |
| Hard cases | 28 of 36 | 27 of 36 | 24 of 36 |
| Current for seconds / at most, with reserve | 3.5 / 6.1 A | 3.4 / 7.5 A | 3.1 / 7.2 A |
| Everything blocked at once | 20 A | 21 A | 22 A |
<!-- overview: end -->

Sizes, weights and prices come from the CAD and the shops, range and direction from geometry, scenes, trials and currents from the simulator. Prices are parts for the arm without its hand and without shipping or tax.

The old arms fail three scenes because they have no wrist. The other two they miss by little: they hang at 24° where 17° is the limit, and they point 9° past the mark where 8° is.

**Three limits it misses.** All were set before the first drawing, and all stay as they were.

- **Hard cases: 24 of 36, and 26 were wanted.** `character` passes 28 and `expressive` 27. The new body falls in 5 of them, `expressive` in 4, with servos that are too soft or with everything at its worst at once. One count can hang on hundredths of a gram, so every body also ran them a little lighter and heavier: 28 to 29, 26 to 27, and 24 to 25 for the new one. **So the new arms cost Kibi about two hard cases.** They do not help it to stand.
- **Without power the arm drops a little faster than the old one,** 0.22 s to the bottom instead of 0.24. It should not have been faster. Nothing holds it but the friction in the servos, as in the old arm.
- **On the example supply with a nearly empty battery it passes 17 of the 18 required trials,** where the old bodies pass all. After leaning back by 1° it is quiet after 1.09 s, and 1.0 s is the limit. It does not fall. A little lighter and heavier it passes 71 of 72. The supply itself gives enough current. So Kibi leaning back is what to look at first when a real supply is chosen.

## What the new arm can do that the old one cannot

![Rest, greeting, pointing, palm up, a rod, and back to rest](pictures/scenes.png)

- **It turns its palm.** 90° to both sides, by a servo of its own, without moving the shoulder or the elbow. Palm up, palm down, thumb up and palm to a person are four different gestures now.
- **It hangs closer.** 16° from the body instead of 24°. The concept art shows 17°. At 15° a finger touches the shin when both hips lean as far as they go.
- **It is slimmer where it shows.** The shoulder is 33 mm deep instead of 42, or 29 without the clip that leads the wires, and the elbow 24 mm wide instead of 42.
- **It weighs about the same** as the arm of `expressive`, and shoulder and palm stay where they were.

It does **not** grip better. That is still the hand, and the hand is unchanged. It is also not stronger: the shoulder has less to spare than the old one.

**Where the palm can be, and which way it can face there.** Every joint goes through its travel in steps of 7.5°, and poses that come too close to the body do not count. "In front" is more than 3 cm in front of the shoulder. A direction counts within 15°. [arm_reach.py](../../engine/character/arm_reach.py)

<!-- reach: begin -->
| | Space the palm gets to | Of that in front | Palm can face up | down | a person | the middle | Ways it can face, in front |
| --- | --: | --: | --: | --: | --: | --: | --: |
| `character` | 1.56 l | 0.67 l | 0% | 14% | 0% | 0% | 5% |
| `expressive` | 1.50 l | 0.65 l | 0% | 15% | 0% | 0% | 5% |
| `articulate` | 1.98 l | 0.84 l | 28% | 55% | 19% | 75% | 28% |
<!-- reach: end -->

## How it works

**Both servos lie side by side in the upper arm.** In the old arm each servo sits *in* its joint, so every joint is as wide as a servo and its fork. Here the joints hold only gears and two small ball bearings, and the servos fill the part of the arm that is thick anyway.

![The shoulder pulled apart, and cut open](pictures/shoulder.png)

**Shoulder.** The pitch servo stays in the chest and turns a yoke. The arm hangs in the yoke on one M3 screw. A gear on the yoke stands still, and the gear of the roll servo climbs around it, so the arm swings itself out. The ring is less than half a circle: it slips in from the side and comes off with three screws.

![The elbow pulled apart, and cut open](pictures/elbow.png)

**Elbow.** The same pair of gears, the other way round. The servo sits still in the upper arm, and its gear turns the ring with the forearm on it. Two printed parts, a pinion and a ring, make all eight bevel gears of a robot.

**A spring takes the play away.** Printed bevel gears have play, about 0.9° here, and with the play of the servo a hand would wobble. One soft torsion spring sits *inside* the gears of each hinge and pushes the same way as the weight of a hanging arm. The teeth then always touch on the same side. It costs the servo little, because it is far too weak to lift anything.

![The wrist pulled apart, and cut open](pictures/wrist.png)

**Wrist.** The hand plugs into a cup that turns in two flat ball bearings, with the same square socket and the same screw as before. A 4.4 g servo beside it turns the cup through two spur gears, 18 to 12 teeth, so its 120° become 180°. A lug on the cup meets a stop at 93°. The lead of the hand lies in a U that rolls along the forearm. It never pulls or twists.

**Without the servo the wrist clicks.** The same forearm takes a printed pawl instead, and the hand can be set by hand every 30°.

**Where the load goes.** From the palm through the socket into the cup, over the two wrist bearings into the forearm frame, over the two small bearings and the M3 axle of the elbow into the upper arm, and the same way through the shoulder into the yoke. The yoke sits on the horn of the servo in the chest, as the old arm did. The gears carry only what turns the joint.

## Range, and what ends it

![Every joint at both ends of its travel](pictures/range.png)

A script turns each joint on past its limits until two parts meet, with everything else at rest.

<!-- ends: begin -->
| Joint | Asked for | Free in the CAD | What would meet first, and last |
| --- | --- | --- | --- |
| Shoulder, forward | −60 to 110° | −109.1 to 116.8° | hair back and upper arm inner half; hair front and upper arm inner half |
| Shoulder, outward | 9 to 110° | 7.5 to 121.3° | forearm shell and hip fork; shoulder roll pinion and shoulder yoke |
| Elbow | 0 to 118° | −2.2 to 120.7° | forearm frame and upper arm outer half; elbow pinion and forearm frame |
| Wrist | −90 to 90° | −93.1 to 93.1° | forearm frame and wrist rotor |
<!-- ends: end -->

- **The shoulder has no stop of its own forwards,** as in the old arm. The hair comes first, and only the limit in the servo keeps the arm out of it.
- **Outward, and at the end of the elbow's bend, a gear would meet the frame.** The limits in the servos end 11° and 2.7° before that.
- **Elbow straight and wrist both ways** end at stops made for it: a lug on the forearm, and a lug on the cup between two teeth.

The old arm turns −60 to 110°, 17 to 110° and 0 to 115°, and has no wrist. `fit articulate` turns every joint through the travel that is asked for and proves each step in between, not just the ends.

## Wires

![The way of the wires, with the shells off](pictures/wires.png)

Five thin wires pass the shoulder: two for power, one for the servo bus and one pulse each for hand and wrist. Each crossing is one free loop between two holes. `arm_leads.py` bends a wire of the right length through every pose and checks it against the parts.

| Crossing | Free wire | Holes are apart | Sharpest bend |
| --- | --: | --: | --: |
| Chest to yoke | 47.5 mm | 20 to 34 mm | 3.2 mm |
| Yoke to upper arm, across the axis | 14 mm | 12.5 to 13.3 mm | 4.6 mm |
| Upper arm to forearm | 43 mm | 21 to 31 mm | 3.3 mm |
| Wrist | 53 mm | always the same | 3.07 mm |

The loops behind shoulder and elbow stand out by 1 to 2 cm and can be seen from behind. A soft wire may lie differently than this drawing, so the first real arm has to show that nothing catches.

## Compared by the same rules

[requirements.json](requirements.json) was written before anything was drawn. [candidates.json](candidates.json) holds every idea with its sources, [parts.json](parts.json) every price and strength, and [study.json](study.json) what came out. `python engine/character/arm_study.py --write` works it out again. An idea first has to pass every limit. Only then are the rest compared, and no score adds millimetres to dollars.

<!-- joints: begin -->
| Joint | Known from | Size | Arm heavier than now | Holds with, of rated (worst mix) | Play with the spring at work (worst mix) | Play without | Tooth or string, of its strength (worst mix) | Servos | Verdict |
|---|---|--:|--:|--:|--:|--:|--:|--:|---|
| **shoulder** | | | | | | | | | |
| fork | CAD | 42.3 mm | +0.0 g | 51% (70%) | 0.5° (0.5°) | 0.5° (0.5°) | – | CA$115 | fails: too deep |
| one-sided fork | sums | 37.8 mm | -4.5 g | 51% (70%) | 0.5° (0.5°) | 0.5° (0.5°) | – | CA$115 | fails: too deep |
| bevel gimbal | CAD | 32.8 mm | -1.5 g | 60% (93%) | 0.0° (0.0°) | 1.4° (2.3°) | 36% (56%) | CA$115 | **nobody beats it** |
| bevel gimbal, no spring | sums | 32.8 mm | -2.2 g | 57% (89%) | 1.4° (2.3°) | 1.4° (2.3°) | 36% (56%) | CA$115 | fails: too much play |
| bevel gimbal, carrying spring | sums | 34.8 mm | +1.0 g | 39% (68%) | 1.4° (2.3°) | 1.4° (2.3°) | 36% (56%) | CA$115 | fails: too deep, too much play |
| differential | lower bound | 32.8 mm | -22.1 g | 26% (41%) | 2.2° (4.1°) | 2.2° (4.1°) | 36% (56%) | CA$115 | fails: too much play, does not fit |
| strings | lower bound | 32.8 mm | -22.1 g | 48% (80%) | 1.5° (2.8°) | 0.5° (0.5°) | 23% (37%) | CA$115 | fails: too much play, does not fit |
| **elbow** | | | | | | | | | |
| fork | CAD | 42.3 mm | +0.0 g | 17% (23%) | 0.5° (0.5°) | 0.5° (0.5°) | – | CA$58 | fails: too wide |
| bevel hinge | CAD | 24.2 mm | -1.5 g | 22% (35%) | 0.0° (0.0°) | 1.4° (2.3°) | 36% (56%) | CA$58 | **nobody beats it** |
| bevel hinge, no spring | sums | 24.2 mm | -2.1 g | 17% (27%) | 1.4° (2.3°) | 1.4° (2.3°) | 36% (56%) | CA$58 | fails: too much play |
| bevel hinge, SC09 | sums | 24.2 mm | -8.9 g | 44% (70%) | 0.0° (0.0°) | 1.4° (2.3°) | 36% (56%) | CA$13 | **nobody beats it** |
| string and spring | sums | 20.4 mm | -3.0 g | 20% (34%) | 0.3° (0.8°) | 0.5° (0.5°) | 21% (32%) | CA$58 | **nobody beats it** |
| rods | lower bound | 38.4 mm | +0.0 g | 33% (45%) | 0.5° (0.5°) | 0.5° (0.5°) | – | CA$58 | fails: too wide |
| **wrist** | | | | | | | | | |
| fixed | CAD | 34.8 × 27.6 mm | +0.0 g | – | – | – | – | – | fails: does not turn by itself |
| clicks | CAD | 28.1 × 27.6 mm | -5.0 g | – | – | – | – | – | fails: does not turn by itself |
| servo and spur gears | CAD | 28.1 × 27.6 mm | -1.5 g | 35% (64%) | 3.0° (4.7°) | 3.0° (4.7°) | 20% (32%) | CA$14 | **nobody beats it** |
| gearmotor in the axis | lower bound | 28.1 × 27.6 mm | -0.9 g | 19% (33%) | 0.5° (0.5°) | 0.5° (0.5°) | – | CA$36 | fails: does not fit |
| bus servo | lower bound | 28.1 × 27.6 mm | +7.3 g | 9% (17%) | 2.3° (3.9°) | 2.3° (3.9°) | 20% (32%) | CA$13 | fails: does not fit |
| servo above the elbow | lower bound | 28.1 × 27.6 mm | -0.5 g | 22% (42%) | 1.1° (1.3°) | 1.0° (1.0°) | 7% (11%) | CA$14 | fails: does not fit |
<!-- joints: end -->

"Known from" says how far an idea went. *CAD* is drawn part by part, *sums* has its lengths and loads worked out, and a *lower bound* is what it needs at least. "Nobody beats it" means that no other idea is as good or better in every column.

- **Why not a differential in the shoulder?** Two motors in the chest that share both directions would be the prettiest answer. There is no room for a second servo in the chest: it runs into the bus board, the regulator, the battery and the cup of the neck.
- **Why not strings?** A string elbow is a real rival: 4 mm slimmer, a little lighter, silent, and with a third of a degree of play instead of none. But knots creep, a string has to be tightened again, and when it breaks the forearm drops. With gears that need no tuning on the table, it is the second choice and not the first.
- **Why not the cheaper SC09 in the elbow?** It saves about CA$45 an arm. Its horn is plastic and it reports its angle with a potentiometer. Its case is 2 mm shorter and its horn has other holes, so it needs its own pinion and packing, which are not drawn. Until then the engine refuses it there.
- **Why not a gear motor in the wrist?** The smallest one with an encoder is longer than the forearm has room for next to the socket.

<!-- arms: begin -->
| Arm | Known from | Weight with hand | Shoulder deep | Elbow wide | Hangs out | Wrist | Shoulder holds with, of rated (worst mix) | One arm | First arm, whole packs | Verdict |
|---|---|--:|--:|--:|--:|---|--:|--:|--:|---|
| character | CAD | 101 g | 42.3 mm | 42.3 mm | 24° | fixed | 40% (56%) | CA$183 | CA$217 | fails: too deep, too wide, hangs too far out, does not turn by itself |
| expressive | CAD | 116 g | 42.3 mm | 42.3 mm | 24° | fixed | 51% (70%) | CA$183 | CA$217 | fails: too deep, too wide, hangs too far out, does not turn by itself |
| revised fork | sums | 112 g | 37.8 mm | 42.3 mm | 24° | fixed | 51% (70%) | CA$183 | CA$217 | fails: too deep, too wide, hangs too far out, does not turn by itself |
| geared, wrist set by hand | CAD | 111 g | 32.8 mm | 24.2 mm | 16° | by hand | 60% (93%) | CA$213 | CA$307 | fails: does not turn by itself |
| geared, turning wrist | CAD | 115 g | 32.8 mm | 24.2 mm | 16° | ±90° | 60% (93%) | CA$231 | CA$325 | passes, another one is better |
| geared, string elbow | sums | 113 g | 32.8 mm | 20.4 mm | 16° | ±90° | 60% (93%) | CA$231 | CA$325 | **nobody beats it** |
| geared, SC09 elbow | sums | 107 g | 32.8 mm | 24.2 mm | 16° | ±90° | 60% (93%) | CA$186 | CA$280 | **nobody beats it** |
<!-- arms: end -->

One arm is what goes into it. "First arm, whole packs" is what somebody pays who has none of it yet.

## What the simulations say

Every number below is written by a script from [bench.json](bench.json), failures included.

**Six scenes, written down before the arm was drawn.** Every angle goes through the command layer to motors with play, friction, delay and a real supply, on the whole robot on its feet. Gates in brackets.

<!-- scenes: begin -->
| Scene | New arm, simulated (limit) | On the stand | `expressive` | `character` |
| --- | --- | --- | --- | --- |
| Rest | pass: hangs at 15.7° (17), gap to the body 5.1 mm (0.5), quiet after 0.0 s (0.4) | pass | **fails**: hangs at 23.6° (17) | **fails**: hangs at 23.7° (17) |
| Greet | pass: joints off 0.3° (3), wrist off 1.6° (6), gap to the head 9.3 mm (1), palm off 16.8° (25), quiet after 0.0 s (0.4) | pass | **fails**: palm off 25.6° (25), has no wrist | **fails**: palm off 25.8° (25), has no wrist |
| Point | pass: aim off 4.6° (8), joints off 0.6° (3), gap to the body 4.9 mm (0.5) | pass | **fails**: aim off 9.2° (8), gap to the body 0.0 mm (0.5) | **fails**: aim off 9.2° (8), gap to the body 0.0 mm (0.5) |
| Present | pass: palm off 7.8° (12), wrist off 1.6° (6), other joints move 0.2° (1.5) | pass | **fails**: palm off 103.1° (12), has no wrist | **fails**: palm off 103.0° (12), has no wrist |
| Fetch | pass: palm away 2.1 mm (8), touches nothing | pass | **fails**: touches torso hips and right forearm, has no wrist | **fails**: touches torso hips and right forearm, has no wrist |
| Offer | pass: palm away 1.6 mm (8), joints off 0.6° (3), gap to the body 5.9 mm (0.5) | pass | pass | pass |
<!-- scenes: end -->

**A gesture that nothing was tuned on.** Kibi beckons: the forearm comes up, and elbow and wrist call twice. It was described before the first drawing and played when the drawing was finished. It passed. Later checks still changed two posts, the stops of the wrist and a wire, so it was played once more with the same settings. The table shows that second run.

<!-- held: begin -->
| Scene | New arm, simulated (limit) | On the stand | `expressive` | `character` |
| --- | --- | --- | --- | --- |
| Beckon | pass: joints off 0.5° (3), wrist off 1.6° (6), gap to the head 16.9 mm (1), quiet after 0.0 s (0.4) | pass | **fails**: has no wrist | **fails**: has no wrist |
<!-- held: end -->

**One arm alone on a post,** with the motors, play and friction of the trials. "On paper" is the same torque worked out by hand from weights, levers and springs.

<!-- bench: begin -->
| | present arm (`expressive`) | new arm (`articulate`) |
| --- | --: | --: |
| Holds itself and 20 g level to the side, simulated / on paper | 73 / 73 mN·m | 79 / 80 mN·m |
| Furthest that the two are apart, in 4 poses with 0 and 20 g | 1.1 mN·m | 1.3 mN·m |
| Sags there by | 2.1° | 2.2° |
| Its fastest step of 55 to 75° takes | 0.59 s | 0.59 s |
| Swings past the end | 0.0° | 0.0° |
| Comes from above and from below to places that differ by | 1.2° | 1.2° |
| Palm off a circle with all joints moving | 4.4 mm | 4.5 mm |
| The same with a weak supply / worn / soft servos | 5.1 / 5.4 / 7.5 mm | 5.2 / 5.5 / 7.8 mm |
| 2 g move the shoulder outward or the elbow by, in the worst of 4 poses | 0.5° | 0.0° |
| The same with broken springs | has none | 1.4° |
| Wrist off / palm from level while the hand opens, points and relaxes | no wrist | 2.2° / 7.6° |
<!-- bench: end -->

So the new arm moves as well as the old one, no better. The springs do what they are there for.

**A loose rod in the real fingers.** The arm has its motors, the hand its strings and springs, and the rod only friction and gravity.

<!-- grip: begin -->
| In the hand | What the arm does | Slips | Tilts | Result |
| --- | --- | --: | --: | --- |
| rod | turns 180° in steps | 1.6 mm | 7° | kept |
| | the same at full speed | 4.7 mm | 22° | **slips too far** |
| handle | turns 180° in steps | 0.8 mm | 2° | kept |
| | the same at full speed | 1.3 mm | 5° | kept |
| thin rod, friction only 0.4 | turns 180° in steps | 0.9 mm | 0° | kept |
| | the same at full speed | 1.0 mm | 4° | kept |
| rod, friction only 0.3 | turns 180° in steps | | | **falls out** |
| ball | turns 180° in steps | | | **falls out** |
| block, friction only 0.3 | turns 180° in steps | | | **falls out** |
| rod | takes it out and puts it on two posts | 0.8 mm | 4° | lands 3 mm beside the goal |
| thin rod, friction only 0.4 | takes it out and puts it on two posts | 0.5 mm | 0° | lands 2 mm beside the goal |
<!-- grip: end -->

![What does not work](pictures/failures.png)

**The 18 standing, greeting and pushing trials of every Kibi.**

<!-- trials: begin -->
| | `character` | `expressive` | `articulate` | `articulate, control.ankle_i=2` |
| --- | --: | --: | --: | --: |
| Weight | 1101 g | 1131 g | 1128 g | 1128 g |
| Required trials | 18 of 18 | 18 of 18 | 18 of 18 | 18 of 18 |
| The same, 0.5 and 1% lighter and heavier | 70 of 72 | 71 of 72 | 72 of 72 | 72 of 72 |
| Hard cases | 28 of 36 | 27 of 36 | 24 of 36 | 24 of 36 |
| The same, 0.5 and 1% lighter and heavier | 28 to 29 | 26 to 27 | 24 to 25 | – |
| Of the failed ones, it falls in | 3 | 4 | 5 | 4 |
| Required trials on the supply D36V50F6, battery nearly empty | 18 of 18 | 18 of 18 | 17 of 18 | – |
| The same, 0.5 and 1% lighter and heavier | 71 of 72 | 72 of 72 | 71 of 72 | – |
| Quiet again after a push up to, in its weakest direction | 40 mN·s | 120 mN·s | 60 mN·s | 40 mN·s |
| First push that knocks it over | 300 mN·s | none up to 300 | 300 mN·s | 300 mN·s |
<!-- trials: end -->

## When something breaks

<!-- faults: begin -->
| What goes wrong | What happens |
| --- | --- |
| Power goes with the arm out level, new arm | Falls to its side in 0.22 s, palm at most 0.96 m/s |
| Power goes with the arm out level, new arm, springs broken | Falls to its side in 0.23 s, palm at most 0.92 m/s |
| Power goes with the arm out level, present arm | Falls to its side in 0.24 s, palm at most 0.83 m/s |
| Wrong zero | Refuses to start: The right side reports 130 deg and can only be between 9 and 110. Its zero is wrong, or its horn sits on another tooth. Calibrate it before it moves |
| Blocked elbow | Hits it at 232°/s, then pushes with 167 mN·m. Noticed after 0.82 s, lets go |
| Servo runs backward | Hits its end at 242°/s, then pushes with 135 mN·m. Noticed after 0.20 s, lets go |
| Elbow falls silent | Noticed after 0.30 s, lets go. Pushes with 8 mN·m until then |
| Blocked wrist | Hits it at 220°/s, then pushes with 37 mN·m. Noticed after 0.80 s, lets go |
<!-- faults: end -->

The command layer, [arm_command.py](../../engine/character/arm_command.py), finds these five faults by itself. It asks 50 times a second where each joint is, and lets go of an arm that runs the wrong way, stands still against something or stops answering. It then refuses every new move until somebody clears the fault. The wrist servo cannot report its angle, so only its current tells that it is blocked. The times in the table count from the start of the move. The elbow meets the block after 0.45 s, so it pushes for just under 0.4 s before it lets go. A sound servo always runs a little behind, in the simulation up to 35 ms, and the layer allows 60 ms before it counts a joint as held. The first real arm has to show how much it is there. The layer also refuses a calibration with which a servo would have to turn beyond its last count.

## What goes together

| | |
| --- | --- |
| Arms | `arms=fork` is the arm drawn first, `arms=geared` the new one. Each side can have its own: `arms.right=geared` |
| Wrists | `wrists=fixed` with the old arm. With the new one `turn` for the servo, or an angle such as `wrists=30` for the pawl that clicks |
| Hands | All six, with either arm. Socket, screw and plug are the old ones |
| Legs | Feet as drawn, or `legs=stand` |
| Refused, with the reason | A turning wrist in the old arm, because the elbow servo fills its forearm. Another servo than the STS3032, or another length than 110 mm, in the new arm. Any of it on a body made of blocks. `extras=wrist` there is another joint: it bends across the forearm |

A program asks through [arm_command.py](../../engine/character/arm_command.py), the partner of the layer for the hands. It says what each arm can do, refuses what it cannot, and never jumps:

```python
arms = Arms({"right": "geared", "left": "fork"}, {"right": "turn", "left": "fixed"}, hang=24)
arms.wake("right", {"front": 1, "side": 23, "elbow": 12})     # what the servos report when the power comes on
arms.ask("right", "present")                                  # palm up. arms.can("left") says that the old arm cannot
arms.at("right", t)                                           # what each servo is told at that moment
```

## What it needs from the electronics

```mermaid
flowchart LR
  host[Controller] -- "half duplex bus, 1 Mbit/s" --> bus[Bus board]
  bus --> big["6 STS3032 of both arms<br>angle, load and warmth come back"]
  host -- "2 pulse pins, 900 to 2100 us" --> wrist[2 wrist servos FS0307]
  host -- "2 pulse pins" --> hand[2 hand servos FS0307]
  wrist & hand -- "0.47 ohm in each ground lead" --> read[4 analogue pins of the controller]
  six[6 V line of the servos] -- "fuse 0.75 A and 470 uF for each hand and each wrist" --> wrist & hand
  six -- "main fuse" --> big
```

| | |
| --- | --- |
| Servo bus | Nothing new. Six STS3032, as before |
| Wrist servo | One more pulse pin per side, 900 to 2100 µs, and one current shunt, the same as for the hand |
| At power-on | The wrist cannot say where it is. It gets no pulse before the first request, and then the one for its middle. Turn the hand there by hand first, or it jumps |
| Torque limits | Set in each servo before the first move: 200 mN·m at the shoulder forward, 180 outward, 180 at the elbow. With PETG gears 138. They stay in the servo if the controller hangs. Every simulation of the new arm has them, as a cap on the voltage of the motor, which is how we read the data sheet. So they cost speed too: the layer asks for 240°/s at most forward and at the elbow and 180 outward, and with PETG gears it has to be 140, 160 and 100 |
| Losing the controller | Bus servos keep their last angle at that limit. The wrist lets go when its pulses stop |
| Supply | A line of 6 V like today. The [overview](#on-one-page) has the currents with our reserve. The example supply D36V50F6 with three cells still gives enough current: 6.2 A for long and 7.8 A at most, where 3.1 and 7.2 A are needed. With a nearly empty battery one of the 18 required trials gets quiet too late on it, as [said above](#on-one-page). `supply=null` stays: no supply is chosen |

## What changed outside the arms

- **Firmer ankles for `articulate`.** The balance controller's slow part went from 2 to 3 (`ankle_i` in [configs.json](../configs.json)). With the value of `expressive` an earlier drawing of the new body passed 17 of 18 required trials: leaning back by 1°, it stood still after 1.4 s instead of 1.0 s. We tried 1.5, 2, 2.5, 3 and 4 at seven weights each, with the required trials only, and took the value in the middle of those that pass. The final drawing passes them with the old value too, as the last column of the trials shows. So this is a small margin, and no reason to call the new body steadier. The value was not tuned again for the trials on a real supply, where one still fails. The bodies with the old arms keep their value.
- **Hanging at 16° and not at 15°,** because of the finger and the shin above.
- **A finger and the ankle of the same side** may now meet in poses where hip, knee and arm all go to their ends. They stand in the list of pairs that whatever moves Kibi has to keep apart, in [trials.json](../trials.json). No move of a trial comes near.
- **Nothing in `character` and `expressive`.** Compared with a run of the revision before: the same 199 and 255 parts, every print file and simulator file identical byte for byte, and every trial with the same result to the last digit.

## What we do not know

- **Printed gears.** Play, strength and wear are assumed. We found no source that measured the play of a printed module 1.2 bevel gear. The first test measures exactly that.
- **The shoulder has little to spare.** Its roll servo holds the worst pose with 60% of what it may give for long, just inside our limit, and with 93% in the worst mix. The old arm uses 51% and 70% for the same load. The difference is the price of the gears: they keep about a tenth of the torque, and the spring takes another 3 mN·m.
- **The spring** has to be wound or ordered to size. Its force is worked out, not measured.
- **The gears are open.** Guards cover the outer side of both pinions, the rest is free to look at and to pinch a finger. A cover belongs over them before a child comes near.
- **Two servos lose their ears.** The STS3032 has four plastic ears that are in the way. They are cut off flush, which ends any warranty.
- **Knocks.** An arm that runs into something, or into its own end because a servo runs backward, stops within a few milliseconds, and the turning motor hits the printed teeth. We give the speed and no force, because the force hangs on how stiff the parts are. The first arm has to show that the teeth survive it.
- **How wires age** in 47 mm loops. The cables of the two servos inside the upper arm are not drawn, only the five wires that pass the joints.
- **How it reads to a person.** The simulation says that the palm faces somebody, not that they feel greeted.

## Try it yourself

```sh
python engine/character.py fit articulate                    # does anything touch, in any joint's travel and in every move? 16 minutes
python engine/workbench.py articulate --full                 # the 18 trials, 36 hard cases and 72 at nearby weights, 10 minutes
python engine/character/arm_scenes.py articulate             # the six scenes. --held-out for the seventh
python engine/character/arm_bench.py                         # loads against paper, rod, faults, play. Compares with bench.json
python engine/character/arm_reach.py                         # where the palm gets to, and what ends the travel of each joint
python engine/character/arm_access.py                        # a screwdriver on every screw, and does every screw hold?
python engine/character/arm_leads.py                         # every wire through every pose
python engine/character/arm_study.py                         # the comparison. Compares with study.json
python engine/character/arm_report.py                        # are the tables above what the files say? --spread runs the hard cases at four more weights, --supply the required trials on a real supply
python engine/tests.py test_arms                             # planted faults: a reversed joint, a missing gear, a glued rod and more
```

A run gives the same numbers every time on the same machine: nothing is random except the fit check's 200 poses, and those come from a fixed list. Python 3.12, MuJoCo 3.3.7, CadQuery 2.7.0, the rest in [requirements.txt](../../engine/requirements.txt). A body is a few lines in [configs.json](../configs.json), an arm in [arms.json](arms.json).
