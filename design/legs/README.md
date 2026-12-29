# Legs

Hips, knees, ankles and shoes drawn for Kibi, with bought servos only as motors. Frames, cranks, rods and shells are printed, bearings, screws and ball links are bought. **Nothing here has been printed, built or measured.** Every number is from the CAD, a data sheet, a sum or a simulation, and says which.

![The old legs, the new ones and the concept art at the same scale](pictures/compare.png)

## The decision

**Build one knee first, and before that pull on one ball link.** The knee has everything the new legs depend on: a joint on two ball bearings, a printed rod with a bearing at each end, a stop, and a servo that sits beside the joint instead of in it. It needs one servo. The plastic ball links in the hip are the weakest part of the whole drawing, and a cord, a scale and about CA$38 of parts tell whether they hold.

**`poised` is the name of the body with the new legs.** It is `articulate` from the waist up, and ten STS3032 as before. `character`, `expressive` and `articulate` stay as they are, `character` stays the default.

```sh
python engine/character.py build poised                    # Kibi on the new legs: page, print files, STEP, simulator files in runs/character
python engine/character/leg_page.py                        # a page that plays what the legs do and where they fail, for a phone too: runs/legs/Legs.html
python engine/character/leg_first.py                       # the small parts to print first
```

[What to print first, and how to test it](first-build.md)

## On one page

<!-- sizes: begin -->
| | Forks, `articulate` | Rods, `poised` | Gate | Concept art |
| --- | --: | --: | --: | --: |
| Hips, side to side | 95 mm | 82 mm | 87 mm | 79 mm |
| One hip, over its turning parts | 45 mm | 27 mm | 36 mm | 32 mm, the thigh |
| Knee, width | 45 mm | 33 mm | 40 mm | 35 mm |
| Shin, width | 44 mm | 43 mm | 44 mm | 41 mm |
| Leg, front to back | 29 mm | 47 mm | 47 mm | 43 mm |
| One leg | 191 g | 189 g | 200 g | |
| All of Kibi | 1128 g | 1137 g | | |
| Printed parts, legs and pelvis | 23 | 39 | | |
| Ten servos | CA$575 | CA$575 | | |
| The rest, as much as goes in | CA$43 | CA$97 | | |
| The rest, in whole packs | CA$60 | CA$161 | | |
| Servos and joints in the legs | 10 | 10 | | |
| Hip, sideways, turns from | -15 to 15° | -15 to 15° | -15 to 15° | |
| Hip, forward, turns from | -30 to 85° | -20 to 65° | -20 to 65° | |
| Knee, turns from | 0 to 100° | 0 to 85° | 0 to 85° | |
| Ankle, forward, turns from | -30 to 36° | -20 to 43° | -20 to 43° | |
| Ankle, sideways, turns from | -19 to 19° | -15 to 15° | -15 to 15° | |
<!-- sizes: end -->

<!-- trials: begin -->
| | Required | A little lighter or heavier | Hard cases | Falls | Push it stands without a step | Servos draw while it stands |
| --- | --: | --: | --: | --: | --: | --: |
| `character` | 18 of 18 | 70 of 72 | 28 of 36 | 3 | 40 mN·s | 0.15 A |
| `expressive` | 18 of 18 | 71 of 72 | 27 of 36 | 4 | 120 mN·s | 0.15 A |
| `articulate` | 18 of 18 | 72 of 72 | 24 of 36 | 5 | 60 mN·s | 0.17 A |
| `poised` | 18 of 18 | 68 of 72 | 26 of 36 | 2 | 200 mN·s | 0.15 A |
<!-- trials: end -->

The first table is from the CAD and the shops, the second from the simulator. Prices are without shipping and tax.

**What the new legs turn less:** the hip 10° less back and 20° less forward, the knee 15° less, the ankle 4° less to each side. No trial, task or scene of the arms uses that part. A deep squat or a high knee would. The ankle turns 7° further up, and that is what lets Kibi dip.

**What it misses.** All limits were set before the first drawing, in [requirements.json](requirements.json), and none was moved after it.

- **Hard cases: 26 of 36, and 27 were asked.** `articulate` passes 24. The new legs fall in two of them, the old ones in five.
- **At slightly other weights: 68 of 72, and all were asked.** The four are standing trials that settle up to 0.9 s late. Kibi does not fall there. It creeps by a last millimetre, [more below](#what-the-simulations-say).
- **Play: 2.9° at the hip with everything at its worst, and 2° were asked.** New it is 0.9°, and 1° is allowed.
- **Strength: four parts bear less than three times a hard landing.** The plastic ball link of the hip bears 1.2 times, three ball bearings between 2.6 and 2.9 times.

## What Kibi can do on them that it could not do before

![Rest, dip, one foot, a step, and the same Kibi pointing](pictures/moves.png)

- **It stands on one foot for more than a second without straining a servo.** The old hip servo holds 222% of its rated torque meanwhile and gets hot. In the new hip a crank and a rod give the servo a leverage of two to three, and it holds 89%.
- **It dips by 25 mm and comes up again.** The old ankles stop at 36° and would have to go to 43°.
- **It takes pushes better.** After a push of up to 200 mN·s from any side it is still again within a second. With the old legs that ends at 60, and at 300 they fall. The new ones do not.
- **It stands on a nearly empty battery.** All 18 required trials pass there, at five weights. That is mostly better settings, [not better legs](#what-the-simulations-say).
- **It puts one foot 15 mm ahead,** slowly, and more reliably than before. That is one step from standing to standing, planned in advance. It is not walking.
- **It has hips.** 82 mm instead of 95, and 27 mm across a joint instead of 45. The thigh is one slim tube from the front.

What it does **not** do: walk, turn on its feet, get up, or catch itself with a step.

<!-- tasks: begin -->
| Task | New legs | Old legs | New legs in 10 other cases | Old legs there |
| --- | --- | --- | --: | --: |
| Down by 25 mm and up | pass. 100% of the way, servo at 45% of rated | refused: right ankle pitch turns from -30 to 36 deg and would have to go to 43.2 | 10 of 10 | 0 of 10 |
| Bow by 10° | pass. 11.0°, servo at 29% of rated | pass. 11.3°, servo at 28% of rated | 9 of 10 | 9 of 10 |
| Nine tenths of the weight on each foot | pass. 85% reached, servo at 28% of rated | **fails** on share reached. 84% reached, servo at 55% of rated | 12 of 20 | 0 of 20 |
| Point ahead, standing on one foot more | pass. 71% on that foot, servo at 39% of rated | pass. 73% on that foot, servo at 56% of rated | 20 of 20 | 20 of 20 |
| Lift one foot for a second | pass. alone for 1.7 s, 7.3 mm up, servo at 49% of rated | **fails** on rated torque. alone for 1.7 s, 6.9 mm up, servo at 111% of rated | 17 of 20 | 0 of 20 |
| One small step ahead | pass. 15.1 mm ahead, alone for 1.1 s, servo at 47% of rated | pass. 15.1 mm ahead, alone for 1.1 s, servo at 96% of rated | 19 of 20 | 14 of 20 |
<!-- tasks: end -->

The old legs were played on one foot only for this comparison. The command layer refuses it, because their hip servo would have to hold 74% of the most it can push, and 70% is allowed.

"Of rated" is the average over the whole task here, as in every trial, so a short strain hardly shows. The moment itself stands [below](#what-carries-the-weight). Every task runs once as drawn and in ten other cases: worn joints, slippery or sloping floor, soft or sticky servos, more weight, slower answers. Down and bow are the same on both sides, the other four count for each foot. [leg_moves.py](../../engine/character/leg_moves.py) says how each is planned and scored.

## How it works

**The servos move out of the joints.** In the old legs every servo sits inside its joint and holds it between its horn and a printed pin. That makes each joint as wide as a servo is long, and all play, bending and load go through the horn. Here a joint is a plain hinge on two ball bearings, and its servo stands where there is room. It turns a small crank, and a rod pulls a lever on the other part.

| Joint | Servo | How it pulls |
| --- | --- | --- |
| Hip, sideways | in the pelvis, above its joint | crank and rod behind the pelvis, ball links on steel balls |
| Hip, forward | in the thigh | crank and rod inside the thigh, ball links |
| Knee | in the shin, in front | crank and rod in front of the shin, a ball bearing at each end of the rod |
| Ankle, forward | in the shin, behind the other one | crank and rod behind the shin, ball bearings |
| Ankle, sideways | in the shoe | directly, because there is no room for a crank. It works hardest while Kibi stands, and still within its rating |

![The hip, pulled apart and cut open](pictures/hip.png)

![The knee, pulled apart and cut open](pictures/knee.png)

![The ankle and the shoe, pulled apart and cut open](pictures/ankle.png)

**A rod is not a gear.** Its leverage changes with the angle, and near a dead point it pulls hard and moves nothing. So the cranks and rods are placed to stay away from that point over the whole travel. The simulator, the exported models and the command layer all use the true curve, not one ratio.

<!-- rods: begin -->
| Rod | Torque of the servo arrives | Smallest sine at its ends (0.35 asked) | Most it carries (60 N allowed) |
| --- | --: | --: | --: |
| Hip, sideways | 2.06 to 2.87 times | 0.75 | 47 N |
| Hip, forward | 1.29 to 2.34 times | 0.43 | 56 N |
| Knee | 1.27 to 2.21 times | 0.58 | 59 N |
| Ankle, forward | 1.78 to 3.87 times | 0.45 | 59 N |
<!-- rods: end -->

**Range.** Every joint has a printed stop 2° behind the last angle a program may ask for.

![How far every joint turns](pictures/range.png)

## What carries the weight

Rated torque is what a servo can give for a long time. These are the shares of it that each servo needs just to hold the pose, worked out from weights and levers, plus the 2 to 5% that the simulator counts as friction in the ends of a rod. A second sum from the other end of the leg agrees within 4%.

<!-- loads: begin -->
| Share of rated torque at the servo | Standing<br>forks / rods | 80% on one foot<br>forks / rods | On one foot<br>forks / rods | 25 mm down<br>forks / rods | Play at the joint, new<br>forks / rods | Play, all at its worst<br>forks / rods |
| --- | --: | --: | --: | --: | --: | --: |
| Hip, sideways | 24% / 11% | 86% / 34% | 222% / 89% | 24% / 11% | 0.50° / 0.89° | 1.50° / 2.87° |
| Hip, forward | 6% / 5% | 16% / 10% | 28% / 23% | 6% / 5% | 0.50° / 0.87° | 1.50° / 2.79° |
| Knee | 23% / 16% | 11% / 6% | 91% / 69% | 89% / 67% | 0.50° / 0.69° | 1.50° / 2.72° |
| Ankle, forward | 9% / 7% | 16% / 9% | 33% / 22% | 17% / 8% | 0.50° / 0.43° | 1.50° / 1.60° |
| Ankle, sideways | 23% / 23% | 38% / 38% | 68% / 69% | 23% / 23% | 0.50° / 0.50° | 1.50° / 1.50° |
<!-- loads: end -->

**Warmth.** A held servo turns current into heat. How warm it gets hangs on two guesses about air and shells, so compare the columns and do not trust them. [leg_paper.py](../../engine/character/leg_paper.py)

<!-- warm: begin -->
| Held for good | Old legs: hottest | heat there | warmer by | New legs: hottest | heat there | warmer by |
| --- | --- | --: | --: | --- | --: | --: |
| Standing | hip, sideways | 0.05 W | 4 K | ankle, sideways | 0.04 W | 3 K |
| 80% on one foot | hip, sideways | 0.59 W | 47 K | ankle, sideways | 0.12 W | 9 K |
| On one foot | hip, sideways | 3.95 W | 319 K | hip, sideways | 0.64 W | 52 K |
| 25 mm down | knee | 0.63 W | 51 K | knee | 0.36 W | 29 K |
<!-- warm: end -->

**A push, on paper and simulated.** Feet that stay where they are can only catch a push up to a certain size, whatever the controller does. The simulated body stays below it, so nothing invisible holds it.

<!-- paper: begin -->
| | Weight sits up | From there to the edge: side, front, back | Falls apart by a factor e in | On paper no push may be more than | Simulated, still again within a second after |
| --- | --: | --: | --: | --: | --: |
| Old legs | 151 mm | 58, 50, 30 mm | 0.12 s | 531, 453, 274 mN·s | 200, 60, 160 mN·s |
| New legs | 150 mm | 58, 50, 30 mm | 0.12 s | 537, 456, 278 mN·s | 300, 300, 200 mN·s |
<!-- paper: end -->

**Strength.** One leg carries all of Kibi and lands hard, which counts twice. Bold is less than the three times we want as drawn, or the one and a half times with weak plastic and a heavy Kibi. "At its limit" means that something blocks the joint and the servo pushes as hard as it can.

<!-- strength: begin -->
| | Load | It bears | Times over | At its worst |
| --- | --: | --: | --: | --: |
| Hip roll, one MR85ZZ | 38.4 N | 131 N | 3.4 | 2.5 |
| Hip roll, M3 screw | 73.1 MPa | 640 MPa | 8.8 | 7.2 |
| Hip roll, cheek beside a bearing | 2.55 MPa | 35 MPa | 13.8 | 7.1 |
| Hip pitch, one MR85ZZ | 46 N | 131 N | **2.9** | **2.1** |
| Hip pitch, M3 screw | 183 MPa | 640 MPa | 3.5 | 2.9 |
| Hip pitch, cheek beside a bearing | 3.49 MPa | 35 MPa | 10.0 | 5.2 |
| Knee, one MR85ZZ | 44.7 N | 131 N | **2.9** | **2.1** |
| Knee, M3 screw | 178 MPa | 640 MPa | 3.6 | 2.9 |
| Knee, cheek beside a bearing | 3.22 MPa | 35 MPa | 10.9 | 5.7 |
| Ankle pitch, one MR85ZZ | 27 N | 131 N | 4.9 | 3.5 |
| Ankle pitch, M3 screw | 108 MPa | 640 MPa | 6.0 | 4.9 |
| Ankle pitch, cheek beside a bearing | 0.74 MPa | 35 MPa | 47.0 | 24.4 |
| Thigh frame, 25 mm below its joint, 61 mm² left | 2.75 MPa | 35 MPa | 12.7 | 6.6 |
| Shin frame, 14 mm below its joint, 80 mm² left | 2.7 MPa | 35 MPa | 13.0 | 6.7 |
| Hip roll, plastic ball link pulled | 51.3 N | 60 N | **1.2** | **0.7** |
| Hip roll, rod of 21 mm buckles | 51.3 N | 1.34e+03 N | 26.0 | 23.7 |
| Hip roll, the same with the servo at its limit | 47.1 N | 1.34e+03 N | 28.4 | 25.8 |
| Hip roll, M2 pin of a rod end at the limit | 211 MPa | 640 MPa | 3.0 | 2.5 |
| Hip pitch, plastic ball link pulled | 5.48 N | 60 N | 10.9 | 6.6 |
| Hip pitch, rod of 32 mm buckles | 5.48 N | 580 N | 105.9 | 96.3 |
| Hip pitch, the same with the servo at its limit | 56.4 N | 580 N | 10.3 | 9.3 |
| Hip pitch, M2 pin of a rod end at the limit | 253 MPa | 640 MPa | 2.5 | 2.1 |
| Knee, MR63ZZ in the rod | 22.1 N | 58 N | **2.6** | **2.4** |
| Knee, rod of 23 mm buckles | 22.1 N | 646 N | 29.2 | 19.9 |
| Knee, the same with the servo at its limit | 59 N | 646 N | 11.0 | 7.5 |
| Knee, M2 pin of a rod end at the limit | 241 MPa | 640 MPa | 2.7 | 2.2 |
| Ankle pitch, MR63ZZ in the rod | 7.32 N | 58 N | 7.9 | 7.2 |
| Ankle pitch, rod of 37 mm buckles | 7.32 N | 255 N | 34.9 | 23.8 |
| Ankle pitch, the same with the servo at its limit | 59.1 N | 255 N | 4.3 | 2.9 |
| Ankle pitch, M2 pin of a rod end at the limit | 241 MPa | 640 MPa | 2.6 | 2.2 |
| Ankle roll, plain bearing in the post of the shoe | 0.94 MPa | 35 MPa | 37.2 | 19.3 |
| Ankle roll, that post beside its hole | 0.62 MPa | 35 MPa | 56.5 | 29.4 |
| Ankle roll, three M2 screws in the horn, sheared by the turning moment | 11.2 N | 743 N | 66.1 | 50.1 |
| Pelvis on the chest frame, one of four M2.5 | 17.1 N | 188 N | 11.0 | 5.3 |
<!-- strength: end -->

**The plastic ball link of the hip is the weak spot.** No maker of 4 mm ball links says what they hold. We count 60 N, from the better known 2 mm rod ends of igus, and a landing asks for 51. That is why it is tested first and by hand. If it holds less than 5.2 kg on the cord, the hip needs rod ends such as the KBRM-02 of igus, which hold 100 N for long. Those are 9 mm wide, and the pelvis would have to be drawn again around them.

## Compared by the same rules

Nine bodies went through the same sums, and those that can be simulated through the same trials. [study.json](study.json) keeps everything, [leg_study.py](../../engine/character/leg_study.py) makes it again. "Drawn" is real CAD, "simulated" a body with the right weights and joints but without drawn legs, "sums" only calculated.

<!-- compare: begin -->
| | Leg servos | All of Kibi | Legs cost | Holds at rest | 80% on one foot | On one foot | Fold-up factor, soft servos | Required | Hard cases | Falls | Mean lean in them |
| --- | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: |
| **forks**, drawn | 10 | 1128 g | CA$618 | 24% | 86% | 222% | 0.92 | 18 | 24 | 5 | 4.5° |
| **rods**, drawn | 10 | 1137 g | CA$672 | 23% | 38% | 89% | 2.36 | 18 | 26 | 2 | 3.0° |
| **rods, ball links**, sums | 10 | 1137 g | CA$672 | 23% | 38% | 89% | 2.36 | – | – | – | – |
| **coupled knee**, simulated | 8 | 1088 g | CA$460 + frame | 22% | 36% | 94% | 1.81 | 18 | 26 | 3 | 2.6° |
| **coupled knee, sprung ankle**, simulated | 6 | 1088 g | CA$345 + frame | 22% | 36% | 94% | 1.81 | 18 | 26 | 2 | 2.5° |
| **one bend for both**, simulated | 2 | 712 g | CA$83 + frame | 32% | 80% | – | – | 16 | 27 | 0 | 1.9° |
| **six, linked bend**, simulated | 6 | 829 g | CA$282 + frame | 24% | 78% | 162% | – | 15 | 27 | 0 | 1.0° |
| **ten strong servos**, simulated | 10 | 1187 g | CA$257 + frame | 13% | 45% | – | 3.60 | 18 | 23 | 2 | 2.7° |
| **twelve with turning hips**, simulated | 12 | 884 g | CA$474 + frame | 22% | 77% | 159% | 1.19 | 17 | 28 | 4 | 3.8° |
<!-- compare: end -->

"Fold-up" is how much stiffer the ankles are than gravity needs, with servos half as stiff as we think. Below 1 Kibi folds over its ankles, however good the controller is.

<!-- gates: begin -->
| | What it is | What it can do | Limits it misses | Beaten by |
| --- | --- | --- | --- | --- |
| **forks** | Ten STS3032, each inside its joint in a printed fork. What Kibi has now | dip, lean at the hips, catch itself forward and back, put a foot ahead | Hips 95 mm across, 87 allowed; one hip 45 mm wide, 36 allowed; knee 45 mm wide, 40 allowed; 80% on one foot takes 86%, 70 allowed; one foot takes 222%, 100 allowed; with a heavy body and warm servos 306%, 150 allowed; with soft servos the ankles are 0.9 times as stiff as gravity, 1.4 asked; ankle pitch -30 to 36 instead of -20 to 43; 24 hard cases, 27 asked; 5 falls, 3 allowed | nobody |
| **rods** | Ten STS3032 beside the joints. Four of the five in a leg pull with cranks and rods on joints with ball bearings | dip, lean at the hips, catch itself forward and back, stand on one foot, put a foot ahead | 2.9° of play at its worst, 2 allowed; 26 hard cases, 27 asked; 4 parts bear less than 3 times their load, the weakest 1.2 times | nobody |
| **rods, ball links** | The same with plastic ball links at knee and ankle too, instead of ball bearings | dip, lean at the hips, catch itself forward and back, stand on one foot, put a foot ahead | 1.3° of play, 1 allowed; 4.3° of play at its worst, 2 allowed | nobody |
| **coupled knee** | Eight servos. The rod legs without knee servos: a rod between hip and shin bends the knee twice as far as the hip, and a spring helps it | dip, catch itself forward and back, stand on one foot | 2.9° of play at its worst, 2 allowed; hip pitch 0 to 42.5 instead of -20 to 65; 26 hard cases, 27 asked | coupled knee, sprung ankle |
| **coupled knee, sprung ankle** | Six servos. The same, and nobody drives the ankles forward and back: a spring as stiff as the servo and a damper hold them. The simulator plays it with ankle servos that never answer a lean, which is kinder than a real spring | dip, catch itself forward and back, stand on one foot | 2.9° of play at its worst, 2 allowed; hip pitch 0 to 42.5 instead of -20 to 65; 26 hard cases, 27 asked | nobody |
| **one bend for both** | Two servos: one leans both legs sideways, one bends both knees. Flat feet, no ankle joint forward | dip | Standing takes 32% of rated torque, 25 allowed; 80% on one foot takes 80%, 70 allowed; cannot bring its weight over one foot; nothing holds the ankles forward and back; no hip roll; no hip pitch; no knee; no ankle pitch; no ankle roll; 16 of 18 required trials | not compared, another upper body |
| **six, linked bend** | Hip roll, a linked bend and ankle roll in each leg. No ankle joint forward | dip, stand on one foot | 80% on one foot takes 78%, 70 allowed; one foot takes 162%, 100 allowed; with a heavy body and warm servos 223%, 150 allowed; nothing holds the ankles forward and back; no hip pitch; ankle pitch -5 to 65 instead of -20 to 43; 15 of 18 required trials | not compared, another upper body |
| **ten strong servos** | Ten STS3215 at the joints. More than twice as strong, 55 g each | dip, lean at the hips, catch itself forward and back, put a foot ahead | One leg 252 g, 200 allowed; cannot bring its weight over one foot; 23 hard cases, 27 asked | not compared, another upper body |
| **twelve with turning hips** | Twelve XL330 with a turning hip, as Microban has it | dip, lean at the hips, catch itself forward and back, stand on one foot, put a foot ahead, turn on its feet | 80% on one foot takes 77%, 70 allowed; one foot takes 159%, 100 allowed; with a heavy body and warm servos 219%, 150 allowed; with soft servos the ankles are 1.2 times as stiff as gravity, 1.4 asked; 17 of 18 required trials; 4 falls, 3 allowed | not compared, another upper body |
<!-- gates: end -->

**What we learned from the others.**

- **Eight servos do nearly the same.** With a rod from hip to shin the knee needs no motor, and the legs pass as many hard cases. Every two servos left out save CA$115. But then the hip cannot move alone: Kibi can no longer lean its body forward over straight legs or lift a foot high. Nobody has drawn that leg yet. It is the first thing to draw if the money matters more than the leaning.
- **Two and six servos cannot catch themselves forward and back,** because they have no ankle joint there. They pass the hard cases with a different, lighter upper body, so their counts do not compare with ours.
- **Stronger servos are the wrong way.** The STS3215 has nearly three times the torque, but each leg gets 60 g heavier, and Kibi passes fewer hard cases.

Considered and not drawn, with the sum that ended each:

<!-- rejected: begin -->
| Not drawn | Fails | Comes to | Limit | Why |
| --- | --- | --: | --: | --- |
| Turning hips on the rod legs | kept | 33 mm of height | 10.1 | length of an STS3032 along its shaft 27.5 + horn and two bearings for a joint that carries the leg 5.5. The battery box ends 10.1 mm above the hip roll axis, and height, shoulder and battery room stay. A servo lying flat would need a gear pair and the room of the two hip roll servos. With it Kibi would be 41 g heavier, cost two servos more, and the hands would not move closer to anybody: head and arms already turn. Look at it again when Kibi has to walk around corners |
| Hip pitch and knee servo side by side in the thigh | hip_wide_mm | 38.8 mm wide | 36 | two servos lying side by side 24 + cranks and rods on both sides, 6.2 each 12.4 + shell 2.4. Tried with 160,000 random sets of lengths as well, and in the best of them parts still overlapped by 0.7 mm |
| Four servos across the pelvis, two rods to each hip | hips_across_mm | 96.6 mm wide | 87 | four servos next to each other, 23 each 92 + gaps and frame 4.6. Both hip servos of a leg in the pelvis would make the lightest leg. The pelvis gets as wide as the present hips |
| Three servos in the shin, a slim foot | leg_deep_mm | 49.4 mm deep | 47 | three servos behind each other, 12 each 36 + a crank in front and one behind, 5.5 each 11 + shell 2.4.  |
| Two rods that share both ankle axes | range_deg | 2 corners | 0 | corners of the asked range that no servo angle reaches: 20 down with 15 out, and from 25 up with 15 in 2. Common in larger robots, because two motors add up. Here the shoe is too low for levers long enough |
| Bevel gears in the hips, as in the arms | strength | 0.625 times | 3 | torque a PETG pair of the arm bears, mN.m 178. The gears of the arm carry a quarter of what a hip has to |
| STS3215 in the rod legs | leg_deep_mm | 51.8 mm deep | 47 | two servos back to back, 24.7 each 49.4 + shell 2.4.  |
<!-- rejected: end -->

## What the simulations say

Friction, play, delay, a sagging supply and noisy sensors are in every run. The controller sees the servo angles and the tilt sensor, never the simulator's contacts or the true position. How we count is in [trials.json](../trials.json), unchanged.

**Is it the legs or the tuning?** Both bodies got the same settings of the balance controller to try, and the same rule picked one: it has to pass all 18 required trials, then the most hard cases count, and within one case the smaller lean. [leg_tune.py](../../engine/character/leg_tune.py)

<!-- tuning: begin -->
| Ankles answer a lean with | learn it with | Old legs: hard cases | falls | mean lean | required | New legs: hard cases | falls | mean lean | required |
| --: | --: | --: | --: | --: | --: | --: | --: | --: | --: |
| 0.8 | 3 | 24 | 5 | 4.5° | 18 | 12 | 4 | 5.0° | 9 |
| 0.8 | 1.5 | 25 | 4 | 4.0° | 17 | 12 | 2 | 4.0° | 10 |
| 0.8 | 0.75 | 24 | 4 | 4.3° | 16 | 12 | 1 | 3.6° | 9 |
| 0.4 | 3 | 21 | 11 | 7.8° | 17 | 26 | 3 | 3.2° | 17 |
| 0.4 | 1.5 | 25 | 5 | 4.9° | 17 | 26 | 0 | 2.5° | 17 |
| 0.4 | 0.75 | 25 | 4 | 4.9° | 15 | 26 | 0 | 2.3° | 16 |
| 0.2 | 3 | 14 | 20 | 12.5° | 13 | 26 | 3 | 3.6° | 18 |
| 0.2 | 1.5 | 23 | 6 | 6.0° | 15 | **25** | **2** | **3.2°** | **18** |
| 0.2 | 0.75 | 21 | 5 | 5.6° | 16 | 25 | 0 | 2.6° | 17 |
| best, hips at half | | **24** | **5** | **4.5°** | **18** | 25 | 2 | 3.2° | 17 |
<!-- tuning: end -->

The winner for the new legs then stood badly on a nearly empty battery. So there was a second round, again the same for both, with hips that answer a sideways lean more firmly. Here 15 standing trials on that battery count before the hard cases.

<!-- second: begin -->
| Ankles answer a lean with | learn it with | Hips answer with | Old legs: required | empty battery | hard cases | falls | mean lean | New legs: required | empty battery | hard cases | falls | mean lean |
| --: | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: | --: |
| 0.8 | 3 | 0.4 | 18 | 14 | 24 | 5 | 4.5° | – | – | – | – | – |
| 0.8 | 3 | 0.2 | 18 | 14 | 24 | 5 | 4.5° | – | – | – | – | – |
| 0.8 | 3 | 0.6 | **18** | **15** | **25** | **5** | **4.4°** | 9 | 3 | 11 | 6 | 5.7° |
| 0.4 | 1.5 | 0.6 | 17 | 15 | 25 | 5 | 4.9° | 18 | 13 | 26 | 0 | 2.5° |
| 0.3 | 1.5 | 0.6 | 15 | 9 | 24 | 5 | 5.2° | **18** | **15** | **26** | **2** | **3.0°** |
| 0.2 | 1.5 | 0.6 | 15 | 9 | 23 | 6 | 6.0° | 18 | 14 | 25 | 2 | 3.2° |
| 0.8 | 3 | 0.8 | 18 | 12 | 25 | 5 | 4.4° | 9 | 6 | 11 | 5 | 5.7° |
| 0.4 | 1.5 | 0.8 | 17 | 15 | 25 | 5 | 4.9° | 18 | 13 | 26 | 1 | 3.0° |
| 0.3 | 1.5 | 0.8 | 15 | 9 | 24 | 5 | 5.3° | 16 | 14 | 26 | 2 | 3.0° |
| 0.2 | 1.5 | 0.8 | 15 | 9 | 21 | 6 | 6.0° | 18 | 15 | 25 | 2 | 3.2° |
| 0.2 | 3 | 0.4 | – | – | – | – | – | 18 | 11 | 26 | 3 | 3.6° |
| 0.2 | 1.5 | 0.4 | – | – | – | – | – | 18 | 10 | 25 | 2 | 3.2° |
<!-- second: end -->

- **Both together.** The new legs on the settings of the old ones are worse than the old legs. A stiffer ankle answers harder, so the controller has to push less.
- **Best against best** the new legs fall in two hard cases instead of five and lean 3.0° on average instead of 4.4°.
- **The failure on the empty battery was tuning.** With firmer hips the old legs pass all 15 there too. `articulate` stays as it was published, and whoever builds it should take these settings.
- **One hard case more is not a difference.** The smaller falls and leans are.
- **Most of what is left is not in the legs.** With its upper body screwed to a stand, `articulate` still passes only 27 of the 36, because its arms do not settle in time. That is exactly the number we asked for, so the limit was as high as this upper body allows.

**Nearly the right weight.** Half a percent more weight can decide whether Kibi is still after 0.4 or after 1.9 s, with every pair of legs. Friction holds the last tenths of a degree until the controller has pushed long enough, and then the body moves by one more millimetre. So we counted over many weights and both batteries:

<!-- around: begin -->
| 90 times put down with a small lean | Pass | Still again after, usually | nine times out of ten | at the latest |
| --- | --: | --: | --: | --: |
| Old legs | 87 of 90 | 0.2 s | 0.8 s | 1.5 s |
| Old legs, tuned | 84 of 90 | 0.2 s | 0.9 s | 2.1 s |
| New legs | 82 of 90 | 0.4 s | 0.7 s | 1.9 s |
<!-- around: end -->

The new legs settle late a little more often than the old ones. We tried seven settings. They gave between 71 and 86 of 90, so none cures it, and we did not switch to the 86 after seeing it. Nobody would see that millimetre, but it is a limit we set, and we miss it.

**Conditions nobody tuned on.** Twelve mixes of weight, play, stiffness, friction, delay, supply and slope, drawn by chance and written down before the first run, and a small computer on the back. The gesture in the last column was in no other trial.

<!-- heldout: begin -->
| Conditions nobody tuned on | Greeting | Offer | Set down leaning back | All | Falls | Mean lean | Pointing on one foot more |
| --- | --: | --: | --: | --: | --: | --: | --- |
| Old legs | 5 of 13 | 10 of 13 | 3 of 13 | 18 of 39 | 1 | 4.23° | right pass, left pass |
| Old legs, tuned | 5 of 13 | 10 of 13 | 2 of 13 | 17 of 39 | 1 | 4.27° | right pass, left pass |
| New legs | 6 of 13 | 9 of 13 | 3 of 13 | 18 of 39 | 0 | 3.12° | right pass, left pass |
<!-- heldout: end -->

**This is a draw in the count.** In conditions this rough both pass just under half. The new legs lean a quarter less and never fall. **It was meant to be played once, and it was played twice.** After the first round of settings the new legs had passed 22 of 39, against 18 and 19. Then the empty battery asked for the second round, and we played it again. So it is no longer quite unseen. The second result is the worse one, and it is the one that counts here.

**Would wider hips or bigger shoes do more?** One number changed at a time, everything else as drawn.

<!-- stance: begin -->
| One number changed | Required | Hard cases | Falls | Mean lean in them | Longest way of a sole (3 mm allowed) |
| --- | --: | --: | --: | --: | --: |
| As drawn | 18 | 26 | 2 | 3.0° | 2.73 mm |
| Hips 3 mm closer | 17 | 26 | 2 | 3.0° | 2.85 mm |
| Hips 3 mm further apart | 18 | 26 | 2 | 3.0° | 2.80 mm |
| Shoes 6 mm narrower | 18 | 26 | 2 | 3.0° | 2.82 mm |
| Shoes 6 mm wider | 17 | 26 | 2 | 3.0° | 2.57 mm |
| Shoes 10 mm shorter | 18 | 26 | 2 | 3.0° | 2.79 mm |
| Shoes 10 mm longer | 17 | 26 | 2 | 3.0° | 2.90 mm |
<!-- stance: end -->

Neither matters. 26 hard cases pass and two fall, whatever the size, and the lean stays the same. The one required trial that three of them miss is once more a Kibi that comes to rest too late. So the hips can be as narrow as the battery between them allows, and the shoes can stay as they are.

**The real supply, with a nearly empty battery.**

<!-- supply: begin -->
| On D36V50F6 with 3 nearly empty cells | As drawn | 99.0% weight | 99.5% weight | 100.5% weight | 101.0% weight | What failed |
| --- | --: | --: | --: | --: | --: | --- |
| New legs | 18 of 18 | 18 of 18 | 18 of 18 | 18 of 18 | 18 of 18 | nothing |
| Old legs | 17 of 18 | 18 of 18 | 17 of 18 | 18 of 18 | 18 of 18 | stand, leaning back: settle s |
<!-- supply: end -->

The supply itself has less to do as well: 1.8 A for seconds and 4.5 A at most with a reserve, where `articulate` needs 3.1 and 7.2. The falls are not the reason: in the trials without one, the servos of `articulate` draw up to 2.6 A together and these 0.8.

**Other upper bodies on the same legs.** The new legs also fit under the two older upper bodies, with the settings found for `poised`. Nothing was tuned again.

<!-- uppers: begin -->
| Upper body | Legs | Required | A little lighter or heavier | Hard cases | Falls | Push it stands without a step |
| --- | --- | --: | --: | --: | --: | --: |
| `character` | old | 18 of 18 | 70 of 72 | 28 of 36 | 3 | 40 mN·s |
| `character` | **new** | 18 of 18 | 72 of 72 | 28 of 36 | 0 | 160 mN·s |
| `expressive` | old | 18 of 18 | 71 of 72 | 27 of 36 | 4 | 120 mN·s |
| `expressive` | **new** | 18 of 18 | 72 of 72 | 29 of 36 | 2 | 200 mN·s |
| `articulate` | old | 18 of 18 | 72 of 72 | 24 of 36 | 5 | 60 mN·s |
| `articulate` | **new** | 18 of 18 | 68 of 72 | 26 of 36 | 2 | 200 mN·s |
<!-- uppers: end -->

- **They help every upper body.** Fewer falls and harder pushes with all three. Under `character` no hard case ends in a fall any more.
- **At nearby weights the two others pass all 72.** We do not know why `poised` is worse there, since all three weigh nearly the same. `character` is close too: it needs up to 0.97 s to come to rest, and 1.0 is allowed.
- **The older arms can reach the crank of the hip.** On `expressive` with these legs every joint alone and every move of the trials is free. But swing an arm 60° back with the elbow bent, and the palm meets the crank behind the hip, in 7 of 200 poses with all joints anywhere. So `fit` calls that mix a fault, and it stays one until the crank has a cover or the arm a limit. In the 200 poses of `poised` it never happened. `character` was only simulated.

**Each joint alone.** `python engine/character.py servo poised` holds the chest and sweeps every joint from stop to stop with its real leverage. No leg joint needs more than 32% of its rated torque for that. A step of 10° takes the hip 0.12 s sideways and every other leg joint 0.05 to 0.08 s, and the slowest one goes from stop to stop in 0.39 s.

## Lifting a foot, and one step

The plan is worked out before the foot moves: first the weight goes over one foot, then the other lifts 7 mm, moves and comes down. Nothing looks at the floor while it happens, because Kibi has no sensor there. In the simulation the floor has to carry it alone, and a run counts only if the lifted sole really has air under all of it.

**This is the limit of these legs, not a start of walking.** It works on a level floor with servos as stiff as we think. With soft servos the foot does not stay up for long enough, and on a floor that slopes sideways Kibi leans too far or the standing foot slides. For real steps the shoe would need a pressure sensor under each corner, and the controller would have to decide where to step while it falls. There is room for the sensor in the replaceable pad.

![Where it fails, and what happens then](pictures/failures.png)

## When something breaks

One thing stops working while Kibi stands, all in the simulator.

<!-- faults: begin -->
| What stops, on the right | New legs | Old legs |
| --- | --- | --- |
| All power goes | tips over, past 20° after 0.47 s | tips over, past 20° after 0.40 s |
| Hip servo, sideways | stays up, 0.3° off and 0 mm lower | stays up, 0.4° off and 0 mm lower |
| Hip servo, forward | stays up, 0.3° off and 0 mm lower | stays up, 0.4° off and 0 mm lower |
| Knee servo | stays up, 0.3° off and 0 mm lower | stays up, 0.6° off and 0 mm lower |
| Ankle servo, forward | stays up, 0.3° off and 0 mm lower | stays up, 0.4° off and 0 mm lower |
| Ankle servo, sideways | stays up, 0.3° off and 0 mm lower | stays up, 0.4° off and 0 mm lower |
<!-- faults: end -->

- **Without power Kibi falls,** as before. Within half a second it has tipped too far to catch. Until somebody has built a brake or a sitting pose that needs no power, a real Kibi stands on these legs only with a slack cord from above.
- **One dead servo does not make it fall while it stands still.** The friction in the servo holds the joint, and the others take the rest. That friction is a guess, and a dead servo while it moves is another matter.

**Does the answer depend on the simulator?** Half the time step, and a floor twice as stiff or half as stiff:

<!-- numbers: begin -->
| New legs | As always | Half the time step | Floor twice as stiff | Floor half as stiff |
| --- | --- | --- | --- | --- |
| Balance | pass, 1.68 s alone | pass, 1.68 s alone | pass, 1.65 s alone | pass, 1.69 s alone |
| Step | pass, 15.1 mm, 1.08 s alone | pass, 15.1 mm, 1.08 s alone | pass, 14.9 mm, 1.05 s alone | pass, 15.1 mm, 1.09 s alone |
| Hello, sloped forward | pass, 1.69° | pass, 1.69° | pass, 1.69° | pass, 1.70° |
| Hello, soft servo | pass, 3.34° | pass, 3.37° | pass, 3.44° | pass, 3.37° |
| Hello, stiff servo | pass, 1.05° | pass, 1.13° | pass, 1.06° | pass, 0.99° |
| Hello, worst forward | fails, 77.42° | fails, 77.39° | fails, 77.30° | fails, 77.27° |
| Offer, worst sideways | fails, 8.18° | fails, 8.10° | fails, 8.33° | fails, 8.16° |
| Hello, worst lively | fails, 2.81° | fails, 2.74° | fails, 2.85° | fails, 2.73° |
<!-- numbers: end -->

## Wires, screws and the order of assembly

![The wires in five poses](pictures/wires.png)

- **Three wires cross each joint** close to its axis, in loops of 33.5 mm at the hip, 25.8 at the knee and 43.1 at the ankle. They touch nothing in any pose and are never tight. [leg_leads.py](../../engine/character/leg_leads.py) tries that in every corner of the travel.
- **Every screw can be reached** with a straight driver of 3 mm when its turn comes, and holds in what it is screwed into. [leg_access.py](../../engine/character/leg_access.py) puts the leg together in 17 steps and checks each one. It found real mistakes before the first print, such as an ankle that did not go onto its own shaft.
- **Shoe, ankle, shin, thigh, hip:** each is finished on the table, then one pin with one screw joins it to the next. A whole leg comes off the pelvis with one screw and two ball links.
- **Shells** go on last and come off first, with one or two screws each. The soft sole and its pad come off without opening the shoe.

`python engine/character.py build poised` writes the parts list and one print file for each part. The thinnest wall is 0.8 mm, two lines of a 0.4 mm nozzle. `python engine/character.py fit poised` moved every joint over its whole travel and Kibi through every move of the trials. No two parts meet. The closest pairs in the legs keep 0.2 mm, a rod beside its shell and the yoke beside the thigh, so a bad print will rub there first.

**Not every mix of angles is free.** One hip alone turns inward only by 5.6°, then the two shins touch. Both hips together sway by the full 15°. With all joints anywhere at once, parts of the legs met in 195 of 600 poses, mostly crossed legs, a shin on a toe cap and a far bent knee on the crank of the hip. [leg_command.py](../../engine/character/leg_command.py) refused every one of them, and in the 364 poses it allowed nothing met. A program that talks to the servos without it can break a leg.

## What changed outside the legs

- **The pelvis is new.** It carries two servos fewer inside and the hip joints on bearings. The battery stays where it was, and the upper body screws on with the same four screws.
- **The upper body is the one of `articulate`.** Nothing above the waist was touched. It still plays all six scenes of the arms.
- **A joint can now be driven by a rod.** The simulator, the exported MuJoCo and URDF files, the sizing and the page know the true curve of each rod. Bodies without rods give the same numbers as before, on one computer down to the last digit. On another one the largest lean in a trial can differ by about 0.01°, because it rounds the weights differently.
- **No supply is chosen.** Electronics, battery and wiring above the hips are as they were.

## What nobody knows yet

- **How much a plastic ball link holds, and how much play it gets.** The hip hangs on it.
- **The play of a printed rod joint.** We count 0.7° at the knee when new and 2.7° with everything at its worst. The limit was 2°.
- **How stiff the servos really are.** Everything in the hard cases hangs on it, and no data sheet says it.
- **How a servo gets rid of its heat** inside a closed shin.
- **How the soles grip,** how the pads wear, and what a fall breaks.
- **An old small mistake stays in:** the sum of the loads counts the fingers of a moving hand twice at the hips, at most 4 mN·m, 3% of rated. It makes the loads look slightly higher in every body with moving hands. Correcting it would change published numbers of the older bodies.

## Where the ideas come from

- **Servos away from the joint, with rods:** [ToddlerBot](https://arxiv.org/html/2502.00893v4) drives its knees through a parallel linkage to keep the legs light. [MiniLoong](https://github.com/loongOpen/MiniLoong) stands on five motors in each leg with one at the ankle. Disney's [hybrid leg](https://la.disneyresearch.com/wp-content/uploads/Design-and-Fabrication-of-a-Bipedal-Robot-using-Serial-Parallel-Hybrid-Leg-Mechanism-Paper.pdf) found that printed links without bearings lose a lot to friction and break, which is why ours have them.
- **Two motors on one ankle** add up in larger robots. [A comparison of ankle drives](https://arxiv.org/abs/2509.16469) likes that best. In a shoe this low there is no room for the levers.
- **How stiff an ankle has to be:** [people](https://pmc.ncbi.nlm.nih.gov/articles/PMC2290720) stand with ankles that are less stiff than gravity asks for and correct all the time. A servo that answers 10 to 30 ms late cannot do that well, so ours has to be stiffer than gravity.
- **Rod ends:** [igus KBRM-02](https://tw.c.misumi-ec.com/book/IGU1_ENG_M03/pdf/0016.pdf), 200 N for a moment and 100 N for long, but 9 mm wide. **Ball links:** [Tamiya 50590](https://rcjaz.com/tamiya-50590-ball-connector-4mm-49-sp590-p-3726.html), 4 mm balls. **Bearings:** [MR63ZZ](https://www.lily-bearing.com/products/mr63zz/).
- [What we took from other small robots before](../../reference/inspiration.md), and the [legs of the 25 cm Kibi](../../reference/kibi-25cm/).

No CAD or code of others is in these files.

## Try it yourself

```sh
python engine/character.py build poised                      # everything for one Kibi. Five minutes the first time
python engine/character.py fit poised                        # do parts meet in any pose? 20 minutes on four cores
python engine/workbench.py articulate poised --full          # 18 required trials, 36 hard cases, 72 at nearby weights, pushes. 5 minutes for each body
python engine/character/leg_study.py                         # the comparison. --trials plays what is missing
python engine/character/leg_report.py                        # are the tables above what bench.json says? --tasks --held-out --faults --numbers --supply --around play them again
python engine/character/leg_loads.py                         # strength
python engine/character/leg_paper.py                         # pushes and warmth on paper
python engine/workbench.py --full --out runs/uppers -- "character leg_drive=rods limits.hip_pitch=[-20,65] limits.knee=[0,85] limits.ankle_pitch=[-20,43] limits.ankle_roll=[-15,15] control.ankle_p=0.3 control.ankle_d=0.035 control.ankle_i=1.5 control.roll_p=0.6 control.roll_d=0.05 control.sway_d=0.1"   # another upper body on these legs
python engine/character/leg_stance.py                        # hip spacing and shoe size. --write plays them again
python engine/character/leg_access.py                        # a screwdriver on every screw, and every part into its place
python engine/character/leg_leads.py                         # every wire through every pose
python engine/tests.py test_legs                             # planted faults: a rod mounted the wrong way, a missing rod, a loose screw and more
```

A run gives the same numbers every time on the same machine. A leg is a few numbers in [legs.json](legs.json), a body a few lines in [configs.json](../configs.json).
