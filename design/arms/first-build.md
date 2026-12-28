# The first real arm

How to find out for little money whether the printed gears work, then build one elbow, one wrist and only then a whole arm. Every step can say stop. **Nothing here has been ordered, printed or measured.** Prices are from shops only where that is marked. For adults only, never while a child is near: the arm has places that pinch.

**The hand still comes first.** [Its guide](../hands/first-build.md) is as it was, and its steps 1 to 4 need no arm. Step 1 here can be done next to it, because it needs no motor either. A hand from that guide fits this arm without a change.

![The parts to print first](pictures/first.png)

## The order, and what each step costs

In Canadian dollars at 1.4377 for a US dollar, without tax and shipping. Small parts come in packs that last for the whole robot.

| Step | The question | Buy | New money | Bench time, guessed |
| --- | --- | --- | --: | --: |
| **1. Gears by hand** | How much play do printed bevel gears have, and does a spring take it away? | Bearings, spring wire, screws | about 80 | Print 3 h, work 2 h |
| **2. The elbow, one motor** | Does it hold, bend smoothly and last? | One STS3032 and a bus adapter | about 75 | Print 5 h, work 4 h |
| **3. The wrist** | Does it turn a hand without twisting its lead? | One FS0307, two bearings, a lead | about 45 | Print 2 h, work 3 h |
| **4. The shoulder** | Does the hardest joint stay cool? | Two more STS3032 | 115 | Print 4 h, work 4 h |
| Only if PETG gears wear or break | | Gears in PA12 from a print service | 36, for two arms 46 | a week or more of waiting |

**Build the elbow before the shoulder.** Both use the same two gears, the same bearings and the same spring. The elbow works about a third as hard as the shoulder and needs one motor instead of two. If it fails, CA$115 have not been spent.

## What to buy

| Part | For one arm | Sold as | Price | From |
| --- | --: | --- | --: | --- |
| Servo Feetech STS3032 | 3 | single | 57.51 each | search listing, **back-ordered** when we looked |
| Servo Feetech FS0307 | 1 | single | 14.31 | [shop](https://www.pololu.com/product/3420) |
| Ball bearing MR63ZZ, 3 × 6 × 2.5 mm | 4 | 20 | 35.94 | [shop](https://www.lily-bearing.com/products/mr63zz/) |
| Ball bearing MR106ZZ, 6 × 10 × 3 mm | 2 | 10, or single at 6.17 | 16.53 | guess, [single ones](https://www.zoro.com/ezo-ball-bearing-02362in-dia-49-lb-shielded-smr106zzp6mc3srl/i/G2402325) from a shop |
| Spring wire 0.45 mm | 70 cm | 5 m | 8.63 | guess |
| M2 screws, assorted | 30 | box | 12.94 | guess |
| M3 screws, thin nuts, washers | 2 of M3 × 25, 2 nuts, 4 washers | 3 bags | 15.82 | guess |
| Brass spacers 3 × 5 × 3 mm, brass tube 4 × 3.2 mm | 2, and a few mm | 2 packs | 11.50 | guess |
| Silicone leads, plugs, shrink tube | | set | 8.63 | guess |
| Fuse 0.75 A, 0.47 Ω, 470 µF | 1 each | | 3.59 | guess |
| PETG and PLA | about 45 g | | 2 | guess |
| Bus adapter for Feetech servos, for the bench | 1 | single | 15 | guess |

One whole arm without its hand comes to about CA$231 of parts that go into it, and to CA$325 if every pack is new. The old arm costs CA$183 and CA$217.

**What may hold you up.** The STS3032 is the only part that nobody else makes with the same case, and it was back-ordered. The Waveshare SC09 has nearly the same case and costs a quarter. It has half the torque, so it could stand in for the elbow of step 2 but never for the shoulder. Its horn needs a pinion with other holes, which is not drawn yet. All other parts have several sources.

You also need a printer with a 0.4 mm nozzle, a soldering iron, a caliper, a kitchen scale that shows 1 g, a supply whose current can be limited, a clamp, and **safety glasses for winding springs and cutting servos**.

## Print

```sh
python engine/character/arm_first.py                        # the test parts, in runs/arm-first
python engine/character.py build expressive arms.right=geared wrists.right=turn shoulder_span_mm=89.6 moves.palms_mm=160
```

| | Material | Settings |
| --- | --- | --- |
| Pinion, ring gear, wrist gears | PETG for the first try, solid | Layers of 0.12 mm, slowly, lying as in the file. Print three of each and keep the best |
| Yoke, upper arm, forearm frame, wrist rotor, stand, crank, lever | PETG | Layers of 0.16 mm, 4 walls |
| Forearm shell | PLA | Layers of 0.16 mm |

Print the **seat ladder** first. Push a bearing into each seat, tightest first. The one that needs a firm thumb is yours. If it is not the second one, change `outer` under `bearing` in [arms.json](arms.json), for the small one there and for the large one under `wrist`. Do not sand the bearing.

**Wind the springs** on a rod of about 9 mm: 9 turns that end up 11 mm wide in the middle of the wire. Wind one the other way for the left arm. Hold the end of the wire with pliers and wear glasses.

## Step 1: gears by hand

![The gear stand with crank, lever and gears](pictures/gear-stand.png)

1. Press two bearings into the lever, screw the ring gear onto it, put the spring aside for now.
2. Screw the pinion onto the crank. Put the crank into the stand from above, with three rings of printer paper under its flange.
3. Hang the lever between the cheeks and push the M3 × 25 through. The gears should turn without a tight spot. If they bind, add a ring of paper. If they rattle, take one out. Each is worth 0.1 mm.
4. Fix the crank with its handle. Push the end of the lever up and down with a finger and read the caliper.

| Measure | We expect | Good enough | Stop when |
| --- | --: | --: | --- |
| Way of the hole at 50 mm, without the spring | 0.8 mm (0.3 to 1.6) | below 1.6 mm | more than 1.6 mm with every ring of paper |
| The same with the spring in, hanging | 0 | below 0.2 mm | |
| Weight that the spring just lifts there | 9 g at 0°, 13 g at 90° | within 30% | it lifts nothing, or more than 25 g |
| Weight on the lever with the crank held | 281 g is what PETG should bear | 200 g ten times, no white marks at the teeth | a tooth jumps, cracks or bends |
| 200 turns by hand, up and down through 90° | no change | play grows by less than 0.2 mm | dust, squeaking, a tooth thinner than before |

**This decides the design.** If the play with a spring stays above 1° (0.9 mm), the shoulder would wobble. Then try PA12 gears once. If they fail too, the second choice is the [string elbow](README.md), which has no teeth.

## Step 2: the elbow

**Prepare the servo.** Before anything is cut, run it alone on the bus: set its number, let it turn, send it to the middle. Then cut its four ears flush with a fine saw, and cover the case with tape so that no dust gets in. *This ends the warranty.* Compare the case with 12 × 23 × 27.5 mm.

Clamp the **arm flange** to the table. The real yoke screws onto it. The **dummy roll servo** takes the place of the second motor and holds the shoulder still. Then follow the order below. Put the **weight peg** into the socket for the hand.

**The order that works.** A script put a straight screwdriver of 3 mm on every screw in this order, and each one was free. In another order some are not.

1. Yoke onto its horn, four screws.
2. On the table: a pinion onto the horn of each upper arm servo, with four headless screws from behind the horn. Then each horn onto its servo, with the servo's own screw.
3. Roll servo and elbow servo into the inner half of the upper arm. Two bearings with the brass tube between them, the spring, and the axle through the [yoke](pictures/shoulder.png).
4. The ring gear of the shoulder from the side, three screws.
5. The [forearm](pictures/wrist.png) on the table: large bearings, rotor, wrist gear, then the wrist servo with its horn and gear.
6. The forearm onto the upper arm: bearings, spacer, spring, axle. Then the [ring gear of the elbow](pictures/elbow.png). Bend the elbow all the way for its last screw, the driver passes through a nick in the inner half.
7. The outer half of the upper arm, four screws. The forearm shell comes last, after the wires.

| | Setup | Measure | Good enough | Stop when |
| --- | --- | --- | --- | --- |
| **a. No power** | Bend by hand | Any place that drags, both stops, the wire loop behind the elbow | Free from 0 to 118°, the loop catches nowhere | It has to be forced |
| **b. First power** | 6 V, **limited to 0.3 A**, torque limit of the servo at 30%, moves of 2 s | Current, direction, middle | It turns the way the software says. Below 0.2 A | It turns the wrong way, clicks, or the supply reaches its limit |
| **c. Under load** | 0.8 A, limit 180 mN·m, with PETG gears 138 and at most 160°/s. 20 g on the peg at 60 mm | Angle asked and reached, up and down, by a camera from the side | Within 1.5°, no jump at the turn | A tooth jumps, the case is above 60 °C |
| **d. Held back** | Hold the forearm with a stick, never with a finger | When does the software let go? | Within 1 s | It pushes on |
| **e. Many times** | 1000 bends of 60° without anybody touching it, but with somebody beside it | Play as in step 1, warmth | Play grows by less than 0.3°, case below 50 °C | Smell, dust, noise that grows |

The numbers of a real arm go into `Calibration` in [arm_command.py](../../engine/character/arm_command.py): the bus position of each servo while its joint is at 0°, which servos turn the other way, and the pulse at which the palm faces the body. An arm that reports an angle it cannot have is refused before it moves.

## Step 3: the wrist

Tie the lead of the hand to its two holes before the shell goes on. Its free part is 53 mm long and lies as a U. Then:

1. Turn the empty cup by hand from stop to stop. It has to feel the same everywhere.
2. Put the wrist servo in, send 1500 µs, and set the horn so that the lug of the cup points away from both stops.
3. Hang weights on the peg with the forearm level: 178 g at 20 mm, 89 g at 40 mm or 59 g at 60 mm are its limit. It has to turn 20 g at 60 mm smoothly from −90 to 90°. Current below 0.25 A.
4. Turn it 500 times and look at the lead. No kink, no bare wire, no pull at the plug.
5. Put on the hand called `one`. Open, close and point at −90, 0 and 90°. Lay a 10 g tube into it and turn it slowly over a cushion. In the simulation it slips 1.6 mm if the wrist turns in steps, and more than 4 mm at full speed.

**Stop** if the servo hums at rest against a stop, if anything above 0.4 A lasts for half a second, or if the lead gets stiff in one place.

## Step 4: the shoulder

Take the flange and the dummy out. Two more servos, the same way of powering: 0.3 A first, then 1.2 A. This is the joint with the least to spare. Hold the arm straight out to the side, with 20 g in the palm, for one minute, then two, then five.

- **Good:** below 50 °C after five minutes, sags less than 1.5°, comes back to the same place within 1°.
- **Stop:** above 60 °C, or it sags further from minute to minute. Then the arm may wave but not hold, and the software gets a time limit.
- **Pull the plug** with the arm level, over a cushion. In the simulation it is down in 0.22 s, a little faster than the old arm. Keep the space below free.

Only after this goes the arm onto a bust, and only then onto a Kibi that stands.

## Always

- One person at the switch, nobody's fingers in the gears, at the elbow or between arm and body.
- No tests without somebody watching. No children. Nothing hot, sharp, breakable or heavier than 20 g in the hand.
- New wiring gets its first power with the supply at 0.3 A.
- Write what you measure under `measured` in [parts.json](parts.json). The fields are empty on purpose. A number that is worse than ours changes the simulation, not the other way round.
