# The first real leg

How to find out for little money whether the rods hold, then build one knee, one leg and only then two. Every step can say stop. **Nothing here has been ordered, printed or measured.** Prices are from shops only where that is marked. For adults only, and never while a child is near: rods and cranks pinch.

**The hand and the elbow keep their place.** Their guides for the [hand](../hands/first-build.md) and the [arm](../arms/first-build.md) are as they were. Step 1 here needs no motor and can be done next to them, and step 2 borrows the servo and the adapter of the elbow.

![The parts to print first](pictures/first.png)

## The order, and what each step costs

In Canadian dollars at 1.4377 for a US dollar, without tax and shipping. Small parts come in packs that last for both legs.

| Step | The question | Buy | New money | Bench time, guessed |
| --- | --- | --- | --: | --: |
| **1. The ball link** | Does a plastic ball link hold what the hip pulls, and does it rattle? | Balls, plastic ends, M2 rod and screws | about 38 | Print 1 h, work 2 h |
| **2. The knee, one motor** | Does a rod with ball bearings hold, without play, and stay cool? | Bearings, spacers, M3 screws. The servo and the adapter are those of the elbow, or 73 more | about 91 | Print 6 h, work 4 h |
| **3. One leg on the table** | Do all five joints reach the place the software thinks they do? | Four more servos | 230 | Print 8 h, work 6 h |
| **4. Two legs with a dead weight** | Does it stand, sway and catch itself on a loose rope? | Five more servos | 288 | Print 10 h, work 2 days |
| **5. Kibi on top** | | Nothing | 0 | |

**Step 1 comes first because it may change the drawing.** The ball link at the hip is the weakest part of the leg in [our sums](README.md#what-carries-the-weight), and no shop says how much it holds. If it is too weak, the hip gets bigger rod ends, and the pelvis has to be drawn again around them. We should know that before a leg is printed.

## What to buy

| Part | For both legs | Sold as | Price | From |
| --- | --: | --- | --: | --- |
| Servo Feetech STS3032 | 10 | single | 57.51 each | search listing, **back-ordered or sold out in most shops** when we looked |
| 4 mm steel ball on an M2 thread | 8 | 5 | 4.60 | [shop](https://rcjaz.com/tamiya-50590-ball-connector-4mm-49-sp590-p-3726.html) |
| Plastic ends for a 4 mm ball, M2 thread | 8 | 20 | 16.39 | search listing. [Another make](https://vortexhobbies.com/align-ball-link-agnh45045-p-12128.html), 12 for 4.73, was out of stock |
| M2 threaded rod | 80 mm | 300 mm | 4.31 | guess |
| M2 screws, assorted | 88 | box of 150 | 12.94 | guess |
| Ball bearing MR63ZZ, 3 × 6 × 2.5 mm | 8 | 20 | 33.07 | [shop](https://www.lily-bearing.com/products/mr63zz/). If the arm is built too, its pack is enough for both |
| Ball bearing MR85ZZ, 5 × 8 × 2.5 mm | 16 | 20 | 20.13 | guess |
| M2 × 10 with a thin head, spacer 3 × 2.5 mm, thin washer, nut | 8 | 20 | 12.94 | guess. **Look for these first.** A head higher than 1.2 mm or a washer thicker than 0.3 mm does not fit |
| Brass spacers 3 × 5 × 3.8 mm | 16 | 20 | 8.63 | guess, or cut from tube |
| M3 screws, thin lock nuts, washers | 10 | 3 bags | 15.82 | guess |
| Servo leads, double-sided tape | | | 20.13 | guess |
| PETG, PLA and a little TPU 95A | about 180 g | | 8 | guess |
| Bus adapter for Feetech servos, for the bench | 1 | single | 15 | guess |

All of it for two legs, with every pack new, comes to about CA$740. The present legs cost CA$635 in the same way. The guesses may be wrong by a third.

You also need a printer with a 0.4 mm nozzle, a caliper, a kitchen scale and a **luggage scale up to 20 kg**, a supply whose current can be limited, two clamps, thread lock for metal screws, and safety glasses.

## Print

```sh
python engine/character/leg_first.py                        # the test parts, in runs/leg-first
python engine/character.py build poised                     # every part of both legs, in runs/character
```

| | Material | Settings |
| --- | --- | --- |
| Cranks, rods, yoke, ankle | PETG, solid | Layers of 0.12 mm, lying as in the file. The layers then run along the pull |
| Pelvis, thigh, shin, foot | PETG | Layers of 0.16 mm, 4 walls |
| Shells, toe caps, heels | PLA | Layers of 0.16 mm |
| Sole pads | TPU 95A | Layers of 0.2 mm, slowly |

Print the **seat ladder** first. Push both kinds of bearing into their row, tightest first. The one that needs a firm thumb is yours. If it is not the second, change `seat` under `bearing` or `pivot` in [legs.json](legs.json). Do the same with the screws in the two lower rows.

## Step 1: the ball link

1. Print two **ball holders**. Put a ball into each, with its nut from below and a drop of thread lock.
2. Cut 13 mm of M2 rod, screw a plastic end onto both sides until the holes are 21 mm apart, and snap them onto the balls. That is the real rod of the hip.
3. Move the lower holder by hand. Tilt it 15° each way. Nothing may bind.
4. Hang the upper holder on a hook **over a box with a towel, a hand's breadth above it**. Wear glasses, and keep your feet away. Pull down with the luggage scale, or hang a bag and fill it with water, 1 l at a time. Wait ten seconds after each.

| What it stands for | Pull |
| --- | --: |
| Kibi on one foot | 2.6 kg |
| The weight comes down twice as hard | 5.2 kg |
| Something blocks the joint, and the servo pushes as hard as it can | 5.8 kg |
| What we want to be sure of it: three times a hard landing | 15.7 kg |

**This decides the hip.** Below 5.2 kg the hip needs bigger rod ends, such as the [igus KBRM-02](https://tw.c.misumi-ec.com/book/IGU1_ENG_M03/pdf/0016.pdf). Between 5.2 and 15.7 kg it is strong enough to stand, but has less in hand than we want for a foot that comes down hard. Above that it stays as it is.

## Step 2: the knee

The **knee clamp** slides into the real thigh in the place of the hip servo and takes its four screws. Its plate goes on a table, with a clamp on it. So the real thigh, the real shin and the real rod can be tried with one servo.

**Prepare the servo** alone on the bus: give it its number, let it turn, send it to the middle. Then build as [described below](#the-order-that-works), only the shin and the thigh.

With the shin level, **0.25 kg on the screw of the ankle**, 52.7 mm from the knee, is what the knee holds while Kibi stands on one foot. 0.51 kg is a hard landing. Stop there. With the servo holding, that screw may move by 0.6 mm in all. 2.5 mm is the worst the simulation was tried with.

| | Setup | Measure | Good enough | Stop when |
| --- | --- | --- | --- | --- |
| **a. No power** | Bend by hand from 0 to 85° | Drag, both stops, play at the screw of the ankle | The same everywhere. Less than 1 mm of play | It has to be forced, or a rod touches the frame |
| **b. First power** | 6 V, **limited to 0.3 A**, torque limit of the servo at 30%, moves of 2 s | Direction, middle, current | The knee is where [leg_command.py](../../engine/character/leg_command.py) says, within 1.5° | It turns the wrong way, or the supply reaches its limit |
| **c. Under load** | 0.8 A, 60%. Water on the ankle screw, 50 g at a time, up to the weight for one foot | Angle asked and reached, up and down | Within 2° | White marks, a crack, the case above 60 °C |
| **d. Held for long** | The same weight, shin level, 1, 2 and 5 minutes | Sag and warmth | Below 50 °C, sags less than 1.5° | It sags further from minute to minute |
| **e. Many times** | 1000 bends of 40° with somebody beside it | Play as in a | Grows by less than 0.5 mm | Dust, a squeak, a pin that comes loose |
| **f. Power off** | Pull the plug at 40° | Does it stay or sink? | Sinks slowly | It drops at once. Then the legs need a rest to sit on |

If the bearings of the rod wear out first, the pin gets thicker. If the plastic around them does, the rod gets wider.

## Step 3: one leg on the table

Screw the **pelvis** to a board that hangs over the edge of the table, so the foot is in the air. Build the right leg. Set every joint to 0° with a ruler against the frames, read the five positions, and write them as `Calibration`: the software then knows that a servo turns a crank and not the joint.

1. Every joint alone from end to end, at 0.3 A, with the other four held by hand.
2. Measure ten poses with a camera from the side and from the front. Good: every joint within 1.5° of what was asked.
3. Push the sole up with the kitchen scale, 1.1 kg, which is all of Kibi on one foot. Hold for ten seconds. Stop at any sound.
4. Turn the ankle to all four corners of its travel and look at the wires. They may not pull or touch a rod.

## Step 4: two legs with a dead weight

A bag of 700 g of rice in a box on the pelvis, its middle 90 mm above the deck, takes the place of the upper body. **A loose rope from above catches it**, 10 mm of slack, and the floor around it is a mat. Weigh what the rope carries: it has to be nothing while the legs stand.

1. No power, held by the rope. Balance it on its feet by hand and mark where the weight stands. The drawing says in the middle between the ankles, 5 mm off is all right.
2. First power at 1 A in all, knees bent as at rest. Take away the hand, not the rope.
3. Down by 10, then 25 mm. Lean by 3° each way. Then weight on one foot, 60%, 80%, 90%.
4. Nudge it with a finger on a spring scale. In the simulation it stands without a step up to 200 mN·s. Start with a tenth.
5. Pull the plug, with the rope. In the simulation it falls after half a second.

**Lifting a foot is the last thing to try**, and only when everything before it stayed within 20% of the simulation.

| Go on when | Stop when |
| --- | --- |
| Ten minutes of standing below 50 °C, less than 3 A at any time | A servo above 60 °C, a rod end that has come off, a crack |
| It comes back from a lean of 3° ten times out of ten | It rocks for longer than 3 s after a nudge. Then lower the ankle gains by half, once |
| The play of every joint is below 1.5° after all of this | More. Worn legs with 3° of play fall over in some of our simulations |

## Step 5: Kibi on top

Only then the real upper body goes on, first with its arms down and the rope still there. **No Kibi stands free near a child** until somebody who knows about it has looked at rods, screws, battery and the way it falls.

## The order that works

A script put a straight screwdriver of 3 mm on every screw in this order, pulled every part back out of its place, and found nothing in the way ([leg_access.py](../../engine/character/leg_access.py)). In another order some screws are covered.

1. **Pelvis, on the table.** Hip servo from behind into its seat, four screws. Then crank and horn onto its shaft, with the ball already in the crank.
2. **Shoe.** Servo from behind and above into the foot, four screws.
3. **Ankle.** On the table: two bearings into its ears, and its horn from the front with three screws. The fourth hole stays empty. Lay the servo's own screw into the ankle, lower the ankle into the shoe and push it forward onto the shaft. Tighten that screw through the hole behind.
4. **The ring** goes in behind the ankle, then the plain bearing, the M3 × 12 and its nut.
5. **Shin.** Knee servo from the inside, ankle servo from the outside, four screws each. On the table each crank gets its rod, with two bearings and the pin. Then the cranks go onto the servos.
6. Shin into the ankle, M3 × 25 through both. Rod of the ankle onto its pin behind the heel.
7. **Thigh.** Hip servo from behind, four screws, four bearings, crank and horn. Then the thigh over the knee, M3 × 25, and the rod of the knee onto its pin in front.
8. **Yoke** with its two bearings and two balls into the top of the thigh, M3 × 25. Snap in the rod of the hip.
9. The leg onto the tongue of the pelvis, M3 × 30, and the last rod.
10. Wires, then toe cap, heel, shells and the pad under the sole.

**Every M3 screw is an axle.** Tighten its lock nut until nothing rattles, then back by an eighth of a turn.

## Always

- One person at the switch. No fingers between rod and frame, between the thighs or under a foot.
- New wiring gets its first power with the supply at 0.3 A.
- No tests without somebody watching, and none with children or animals in the room.
- Write what you measure under `measured` in [parts.json](parts.json). The fields are empty on purpose. A number that is worse than ours changes the simulation, not the other way round.
