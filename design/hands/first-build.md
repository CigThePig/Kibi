# The first real hand

How to print, build and test one right hand called `one`, in small steps that each cost little and can each say stop. **Nothing here has been ordered, printed or measured.** Prices are from shops only where that is marked. For adults only: the parts are small, and a string under tension can snap back.

![Every part, pulled out the way it goes in](pictures/exploded.png)

## What to get, once the drawing is approved

In Canadian dollars at 1.4377 for a US dollar, without tax and shipping.

| Part | For one hand | One hand | A pair | Price from |
| --- | --- | --: | --: | --- |
| Servo Feetech FS0307 | 1 | 14.31 | 28.61 | [shop](https://www.pololu.com/product/3420) |
| Extension springs, 3 mm outside, 15 mm long, 0.15 N/mm, 0.4 N to start | 2 | 12.94 | 12.94 | guess, pack of 5 of [1942N49](https://www.mcmaster.com/1942N49/) |
| Torsion springs, 0.3 mm wire, 4 turns, 3.2 mm outside | 1 | 5.75 | 5.75 | guess, pack of 10 |
| Steel rod 1.5 mm | 11 cm | 4.31 | 4.31 | guess, one length |
| Steel wire 1 mm | 3 cm | 2.88 | 2.88 | guess, one roll |
| Braided fishing line 0.3 mm | 60 cm | 11.50 | 11.50 | guess, one spool |
| PTFE tube, 1 mm inside, 2 mm outside | 3 mm | 4.31 | 4.31 | guess, one length |
| Self-tapping screws, 5 of M2 x 6 (one of them for the forearm shell) and 1 of M2 x 8 | 6 | 2.88 | 2.88 | guess, one bag |
| Small plug and socket with 3 pins | 1 | 2.88 | 5.75 | guess |
| PLA and PETG, TPU 95A | 14 g, 3 g | 0.72 | 1.44 | guess |
| Fuse, resistor, capacitor for the wiring later | 1 each | 1.44 | 2.88 | guess |
| **Together** | | **64** | **83** | |

**Order first:** one servo, the springs, the rod and the line, about CA$43. Everything after that waits until the finger rig works. The servo is on the list because its ears, shaft and horn were read off a drawing, so the bed in the palm needs a real one to measure.

Also needed: a printer with a 0.4 mm nozzle, a 1.5 mm drill bit to turn by hand, pliers, a file, a kitchen scale that shows 1 g, a caliper, a servo tester or any small controller, and 5 to 6 V from a supply that can be limited to 0.6 A.

**Time**, all guessed: 3 hours of printing for one hand and 4 for the test parts, 5 hours of cleaning, fitting and tying for the first hand, less for the second.

## Print these

```sh
python engine/character/hand_first.py                       # test parts, in runs/first
python engine/character.py build hands.right=one hands.left=open moves.wave_out_deg=25   # both hands, in runs/character/print
```

![The test parts](pictures/first.png)

| | Material | Where it lies | Settings |
| --- | --- | --- | --- |
| Socket, hubs, drum | PETG | As the file has it | Layers of 0.12 mm, solid, slowly |
| Peg, ladder, posts, palm, back, fingers, thumb, forearm shell | PLA | As the file has it. `print.csv` says how much support each needs | Layers of 0.12 mm, 3 walls. Fingers and thumb solid |
| Palm skin and finger pads | TPU 95A | As the file has it | Layers of 0.16 mm, solid, 20 mm/s, dry filament |

Moving parts have 0.2 mm around them and pin holes are 0.1 mm wider in radius than the rod. If the ladder shows that your printer makes holes smaller, change `pin_mm` or drill, not the gaps.

## Put it together

Clean every pin hole with the drill bit, turned by hand. The rod has to **turn** in both inner halves and the thumb, and to **stick** in the palm and both outer halves.

1. **Pads.** Press them into the outer halves with their pegs.
2. **Wires.** Bend both to 10.3 mm between the bends, with ends that stand out 1.5 mm and point the same way.
3. **Fingers.** Join inner and outer halves with their pins. The outer half folds towards its pad.
4. **Spring strings.** Knot one in the lower hole of each inner half, knot on the back. Lead it up through a spring channel, tie it to a spring and push the spring in.
5. **Spring rod.** Push it through the neck of the palm and the upper loops of both springs.
6. **Knuckle.** Set the wires into the outer halves and the ears of the palm, put the fingers in place and push the long pin through. Both digits now snap shut by themselves. If one drags, stop and clear the hole.
7. **Thumb** with its spring and pin. The two eyes of PTFE tube go into the bar under the servo's bed.
8. **Servo.** Send it 1500 µs. Cut the arms of its horn to 3.2 mm. Slide the drum on the hub, screw the hub to the horn. The small hole near the rim of the hub has to point straight at the fingers. If the nearest tooth is more than 3° off, use one of the turned hubs.
9. **Pull strings.** Knot the first at the rim of the hub and two at the drum. Lay the servo into its bed from the back, lead the strings through the eyes to the index and to the three fingers, and the last one up to the lever of the thumb. With the fingers closed and the servo at 1500 µs, tie each so that it is just straight, and put a drop of glue on every knot.
10. **Back cover** with 3 screws, **palm skin** with 1.
11. **Onto the arm.** Forearm shell first, then close the plug, push the peg in and drive the M2 x 8 screw through the hole in the shell.

![Strings, springs and a cut through the index](pictures/inside.png)

## Tell the software about this hand

The three numbers go into `Calibration` in [hand_command.py](../../engine/character/hand_command.py):

1. `zero_us`: start at 1500, open a little and come back in steps of 10 µs until no finger moves any further. It has to stay within 50 µs of 1500, or the hub sits on the wrong tooth.
2. `open_deg`: open in steps of 1° from 44 until the fingers are just straight. Stop there, because further on the servo only pulls against a stop.
3. `point_deg`: the same to the other side.

## Test it in five steps

Keep hands and faces away whenever the servo has power. Film each step.

| | Setup | Measure | Good enough | Stop when |
| --- | --- | --- | --- | --- |
| **1. By hand, no power** | Socket clamped to a table, first with the peg, then with `open`, then with `one` | Does the peg go in by hand, how much does it wobble, does every finger move freely | In and out without a tool, less than 1° of wobble. Fingers fall shut from any angle. They open with less than 40 g on a fingertip (we expect 22) | The socket cracks, a finger sticks, a gap could pinch skin |
| **2. One finger** | Finger rig on the edge of the table, its foot clamped, a small bag on the string. Add 10 g at a time | Weight against knuckle angle, opening and closing, ten times | Within 25% of the table below, and the same angle within 3° each time. Above the opening column the finger opens, below the closing column it closes | A knot slips, the string cuts into plastic, more than 250 g is needed |
| **3. A whole hand** | In the clamped socket, 5 V limited to 0.3 A, slow moves of 2 s. Then 6 V and 0.6 A | Current, angle, sound, warmth after 10 minutes open, 500 cycles, a finger held back with a stick, the plug pulled while open | Below 0.15 A while holding, below 0.25 A while moving, case below 50 °C, same angle within 3° after 500 cycles, blocked fingers push with less than 3 N on the scale | Any smell, a case above 60 °C, a current above 0.4 A for longer than half a second, a string that frays |
| **4. Light things** | The posts from `runs/first`. A tube of 14 mm and 10 g, one of 10 mm and 8 g, later a foam ball of 24 mm | Pick up, turn slowly in all directions, wait a minute, put back. Ten times each | Rods stay in 9 of 10 times and slip less than 3 mm. We expect the ball to fall out if it is smooth, and rods to roll off posts without a notch | Something heavier than 20 g, hot, sharp or breakable |
| **5. On Kibi's arm** | Bust on its stand, only after 1 to 4 | Wave with 0 and 20 g, the gap to the head, wobble of the hand | Never nearer than 1 mm to the head, no wobble you can see from 1.5 m | The hand touches anything, the arm servo gets hot |

What the finger rig should show, worked out from the springs and the friction we assume. `hand_first.py --card` prints it again after a change:

| Knuckle, from straight (0°) to closed (75°) | 0° | 15° | 30° | 45° | 60° | 75° |
| --- | --: | --: | --: | --: | --: | --: |
| Weight that opens it further | 135 g | 148 g | 152 g | 146 g | 131 g | 107 g |
| Weight at which it closes again | 85 g | 99 g | 106 g | 105 g | 96 g | 79 g |

The two rows are apart because of friction. If your rows are further apart, friction is higher than we think, and the first thing to change is the string or its guide, not the servo.

Write what you measure under `measured` in [parts.json](parts.json). Those fields are empty on purpose.

## What may go wrong

- **The smallest parts may not print.** Hub, drum and index have walls of 0.8 to 1.1 mm. If the ladder and the index fail, a 0.25 mm nozzle is the next try.
- **The servo may differ from its drawing.** Measure ears, shaft, boss and horn, and correct `servo` in [hands.json](hands.json) before printing the palm.
- **Knots slip.** Polyethylene line is slick. Use a double fisherman's knot and glue.
- **The hold on the open hand is the hardest work of the servo**, 55% of what it may give for long, 86% in the worst case. If it gets hot in step 3, wave and relax instead of holding, or go on to the stronger servo.
- **A pull at the lead** goes into the servo's solder joints. Fix the lead in its groove before the cover goes on.

If the hand fails for good, `open` still fits the same socket. It costs about a dollar, and a pair of them already changes how Kibi waves.
