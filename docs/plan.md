# The plan for a 35 cm Kibi

**Build one 35 cm test body with a head, arms and legs that can be swapped. Start with the head and arms on a stand, and choose the legs later from tests.**

The face and arms carry most of the character, and waving or offering a cup needs no legs. A stand takes balance out of the first build. Every leg option then bolts on where the stand was.

Nothing has been built or measured yet. The numbers here come from the [sizing tool](../sizing/), which rules things out but cannot prove that anything works.

## Why the old choice of legs no longer holds

At 25 cm the winner was a pair of linked legs moved by two small SC09 servos. At 35 cm the servo that bends the knees would need **150 mN·m just to stand**, and an SC09 can hold 74. The same legs need a stronger servo there, such as the STS3215.

The extra room also brings back larger servos, which didn't fit in the legs of a 25 cm body. So the choice of legs is open again.

![Five Kibis at 35 cm, from a bust on a stand to twelve-servo legs](configurations.svg)

Blue blocks are servos at their real size.

| At 35 cm | bust | linked | six | ten | twelve |
| --- | ---: | ---: | ---: | ---: | ---: |
| Leg servos / all servos | 0 / 7 | 2 / 9 | 6 / 13 | 10 / 17 | 12 / 19 |
| Can do | wave, turn, offer | also sway and dip | also stand on one foot | also step and lean | also turn on its feet |
| Mass | 490 to 630 g | 630 to 790 g | 750 to 910 g | 1,110 to 1,270 g | 800 to 960 g |
| Servos alone, before tax and shipping | CA$313 | CA$397 | CA$595 | CA$571 | CA$751 |
| Weak spot | none found | knee servo works hard in a dip | cannot correct a forward fall, and hip servos near their limit | heaviest | hip servos just over their limit |

This is a snapshot from 24 December 2026. Run the tool for current numbers. "Can do" is what the joints allow, not something that has been shown.

## What is fixed for now

- **Height.** About 35 cm from soles to the top of the head, without the bow. Anything from 32 to 38 cm is fair to test.
- **Character.** Big head, black bob, red bow, simple face on a screen, sturdy feet.
- **First two jobs.** Greet someone (notice, turn, wave) and offer them a cup.
- **Arms.** Two shoulder joints and an elbow on each side, about 110 mm from shoulder to palm. The old arm had no elbow and could not reach a cup.

## What stays open

| Choice | Options | Start with | What settles it |
| --- | --- | --- | --- |
| Look | chibi, middle, slim | middle | You pick from cardboard fronts, step 1 |
| Height | 325 to 375 mm | 350 mm | The same cardboard fronts |
| Servos | SC09, STS3032, STS3215, or XL330 | the three Feetech servos | Bench test, step 2 |
| Shoulder | servo at the joint, or drives in the torso | servo at the joint | Loaded wave on the bust, step 3 |
| Neck | turn, or turn and nod | turn, with room left for a nod | Whether people read the offer, step 3 |
| Holding the cup | in a cradle, or straight between the palms | cradle | Whether the new shoulder turns 16° inward, step 3 |
| Legs | linked, six, ten, twelve | none chosen | Simulation, then a build, steps 4 and 5 |
| Walking | yes or no | not a goal yet | Decide once Kibi stands and greets |

The look affects the legs. In the chibi look the thighs are too short to hold an STS3215 at each knee, so choose the look first.

![The linked legs in three looks at 35 cm, and at 32.5 cm](looks.svg)

## Rules that keep parts swappable

1. **One plate at the waist.** The stand and every pair of legs use the same screw holes and one plug for power and data.
2. **Arms and head come off whole.** Each arm has its own plate and plug, and so does the neck.
3. **One kind of servo bus.** The three Feetech servos can share a bus and a 6 V supply. The XL330 needs different electronics, so it is a separate branch and not a drop-in part.
4. **Motions name body parts, not servos.** Write "right palm to this point" or "lean left". Then the same wave plays on any arm or leg.
5. **One entry per idea.** Every option is a few lines in [configs.json](../sizing/configs.json). The first check takes a second and costs nothing.
6. **Two tested options before a final choice.** Compare at least two on the same test, unless one fails outright.

## The steps

Steps 1, 2 and 4 don't depend on each other and can run side by side.

### 1. Pick the look

Print the [cut-out sheets](looks-to-print.pdf) at 100%, glue them to cardboard and pin on the arms. They show all three looks at 35 cm, with the arms and a 50 mm cup. For another height, scale the body pages and keep the arms and cup at 100%. At 93% Kibi is 32.5 cm tall.

- **Done when** you have picked one look and one height.
- **Cost:** paper and cardboard.

### 2. Test the servos

Buy one SC09, one STS3032, one STS3215 and the Waveshare bus adapter, about CA$103 before tax and shipping. The STS3032 is back-ordered, so start with the other two if needed. Clamp each servo to a table with a 100 mm lever.

| Load to hold | Stands for |
| ---: | --- |
| 40 mN·m | Shoulder with the arm straight out, holding a cup |
| 150 mN·m | Linked legs standing |
| 250 to 350 mN·m, for a second | Hip while standing on one foot |
| 400 mN·m, for a second | Linked legs in a dip |

Stay below each servo's rated torque for long holds and below 60% of its stall torque for a second. Both are in [parts.json](../sizing/parts.json). Measure free play, droop, case temperature after ten minutes, and noise.

- **Done when** each servo has measured numbers, or is ruled out.
- **Look for:** under 1° of free play at a shoulder. The simulated 25 cm shoulder passed with 1° and failed with 1.5°.

### 3. Build the bust

Draw the head, torso and both arms around the servos that passed, on a stand with the waist plate. Fit it together without power first, then power one arm, then both.

- **Shoulder.** Let it turn at least 16° inward, against 3° before. With less, Kibi needs the cradle.
- **Wave.** The arm has to come to rest within 1.5° in 0.4 s after a wave with 20 g in the hand.
- **Cup test.** Run the [six-second offer](inspiration.md#the-six-second-offer) without sound for five people. Ask each what Kibi wants. Handing over the cup is a separate test.
- **Done when** four of the five describe an offer without a hint.

### 4. Compare the legs in simulation

Bring back the full-body simulator and run all four leg options through the same trials: stand, shift weight, dip, wave, offer a cup, and take a light push. Commit the trials and limits before tuning anything. Use the servo numbers from step 2 as soon as they exist.

The simulator was removed with the 25 cm studies because its joints, masses and floor height were written for that body. The parts to reuse are the [physics](https://github.com/CigThePig/Kibi/blob/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research/full-body/plant.py), [balance control](https://github.com/CigThePig/Kibi/blob/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research/full-body/host.py), [trials](https://github.com/CigThePig/Kibi/blob/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research/full-body/trials.py), [scoring](https://github.com/CigThePig/Kibi/blob/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research/full-body/score.py) and [limits](https://github.com/CigThePig/Kibi/blob/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research/full-body/experiment.json). Build the body from `configs.json` instead, with simple blocks for the parts, and add the elbows. First give it the 25 cm body and check that it still gets the old results.

- **Done when** each option has a result for every trial, and one or two are worth building.

### 5. Build the legs

Print the best option and load it with coins, without motors. Tip the stand until the legs rock, and measure the jump. That shows the free play before any servo is at risk. Then add power, and then the bust.

- **Done when** Kibi stands on its own feet and does the greeting and the offer.
- If two options are close, build the one with fewer servos first.

### 6. Settle the design

Freeze the design when all of these are true.

- Every row in the open table was settled by a test or by you.
- Greeting and offer both work ten times in a row on Kibi's own feet, with no hands helping.
- No servo is still getting hotter after ten minutes of use.
- A shoulder or knee servo can be swapped without breaking a part.

Leave polished shells, a custom circuit board and paint until then.

## What would change the plan

| If this happens | Then |
| --- | --- |
| Feetech servos are too loose, loud or hot | Move to the XL330 and Microban's layout. It is sold out until the end of February 2027. |
| People don't read the offer | Try the nod and slower timing before adding arm joints |
| No legs pass the trials | Try bigger feet, then 325 mm, then a wider stance |
| Kibi gets heavier than its estimate | Weigh every part, update the tool and look at the knees first |
| Power dips when several servos move | Expect this. The old 3.3 A supply was chosen for small servos, and one stalled STS3215 draws 2 A. |

## What to do first

Print the cut-out sheets and pick a look. Order the test servos the same day, so they can travel in the meantime.
