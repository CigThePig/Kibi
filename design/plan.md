# The plan for a 35 cm Kibi

**Keep the design open and let tests settle it.** Every idea goes through the same steps: propose, size, simulate, compare, draw, and then check on the bench. What we build first is a test body with a head, arms and legs that can be swapped, starting with the head and arms on a stand.

Nothing has been built or measured yet. The numbers here are estimates and simulations from 24 December 2026.

![Five Kibis at 35 cm, from a bust on a stand to twelve-servo legs](configurations.svg)

Blue blocks are servos at their real size.

## What we are after

| In this order | How we tell now | What only a real part can show |
| --- | --- | --- |
| **Expressive movement** | Hand wobble, tracking, settling and head turn in simulation | Whether people read the greeting and the offer |
| **Low cost** | Price of the servos | The whole robot, shipped and taxed. At 25 cm it was CA$906 |
| **Mechanical reliability** | Hard cases with wear, slopes and weak supplies | Heat, wear, strength and falls |
| **A finished look** | Whether the drives fit inside the shape | Noise, hidden cables, clean seams and easy repairs |

## From an idea to a decision

| Step | What you do | Takes | What it can say |
| --- | --- | --- | --- |
| **1. Propose** | Add a line to [configs.json](configs.json), or type a change. A new drive goes into [parts.json](parts.json), with guesses marked | Minutes | |
| **2. Size** | `size.py`, or *only sizing* in [Try an idea](https://github.com/CigThePig/Kibi/actions/workflows/try.yml) | A second | Ruled out, in doubt or not ruled out |
| **3. Simulate** | `workbench.py`. It builds the body from blocks and runs the trials in [trials.json](trials.json) | 1 minute for each body, 3 with every hard case | Passes or fails each trial, with a page to watch it |
| **4. Compare** | Put two or more in one run. Keep the one that does more, or does the same for less. One hard case more or less counts as the same, because it can be rounding | | What to draw next |
| **5. Draw** | Replace the blocks with real parts and check the fit, cables and assembly | Days | Whether it can be built |
| **6. Bench** | Build the cheapest part that could prove the idea wrong. Put what you measure into `parts.json` and go back to step 2 | Days | The only real answer |

An idea that fails early costs a minute. Change trials and limits before tuning a design, never to rescue one. The [engine guide](../engine/) lists the tools, and which of them still only know the 25 cm body.

## What the first runs say

All five bodies at 350 mm, with the middle look and bought servos.

| | bust | linked | six | ten | twelve |
| --- | ---: | ---: | ---: | ---: | ---: |
| Servos in the legs / in all | 0 / 7 | 2 / 9 | 6 / 13 | 10 / 17 | 12 / 19 |
| Its joints allow | wave, turn, offer | also sway and dip | also stand on one foot | also step and lean | also turn on its feet |
| Sizing | not ruled out | not ruled out | not ruled out | not ruled out | not ruled out |
| Required trials | **4 of 4** | 16 of 18 | 15 of 18 | **18 of 18** | 17 of 18 |
| Hard cases | 29 of 36 | 27 of 36 | 27 of 36 | 23 of 36 | 28 of 36 |
| Falls in the hard cases | 0 | 0 | 0 | 2 | 4 |
| Mass in simulation | 1,061 g with its stand | 712 g | 829 g | 1,187 g | 884 g |
| Servos alone, before tax and shipping | CA$313 | CA$397 | CA$595 | CA$571 | CA$751 |

Twelve is shown with more damping at the ankles (`control.ankle_d=0.08`). Without it, it passes 13 of 18. The other bodies have not been tuned, so the numbers don't rank them yet. To repeat the table, run `python engine/workbench.py bust linked six ten "twelve control.ankle_d=0.08" --full`, which takes about 8 minutes.

**Shown to fail, in this model**

- **Linked and six rock too long.** Set down leaning 2° forward or back, they need more than 2 s to come to rest. The limit is 1 s. They have no ankle joint that could push back. A longer foot hardly helps.
- **Six and twelve slide a little.** A foot travels 3.7 and 3.2 mm when set down leaning to the right. The limit is 3 mm.

**In doubt**

- **The SC09 is a weak elbow.** When it is worn, soft or sticky, the hands end up more than 1.5° away from where they should hold the cup, on every body that uses it. With an STS3032 there, the bust passes 32 of 36 hard cases instead of 29, for CA$89 and 15 g more. The XL330 arms of twelve don't have the problem.
- **More joints, more trouble when worn.** Ten and twelve fall only in the combined worst cases, and linked and six never do.
- **The linked waist** has to turn 14° to each side. The widest one drawn so far turns 12°.

**Not verified**

- Elbow joints, the knee linkage of six and the turning hips of twelve exist only as blocks.
- How long the hip servos can carry more than their rated torque.
- Heat, wear, noise, cables, falls, and whether anyone reads the gesture.

## The character from the concept art

Since 25 December 2026 one body has real parts instead of blocks: `character` in [configs.json](configs.json). It follows the [concept art](concept.jpg) and the [head sheet](concept-head.jpg), with ten-servo legs and an STS3032 at every joint. The [guide](../engine/character/) shows how to change it.

![The drawn Kibi, the same with see-through shells, and pulled apart](character.png)

| | character |
| --- | ---: |
| Servos | 17 STS3032, CA$978 before tax and shipping |
| Mass in simulation | 1,101 g. Sizing had guessed 780 to 940 g |
| Printed | 55 parts, 284 g PETG and 269 g PLA if solid |
| Real parts that touch, at rest, over every joint's travel and during the moves | none |
| Required trials | **18 of 18** |
| Hard cases | 28 of 36, with 3 falls. One of the eight failures comes and goes with a billionth of the weight |
| Hardest worked servo in the trials | 56% of its rated torque |
| Highest current of the servos | 0.6 A in the required trials, 3.6 A in a fall. See [power](#power) |

**What the drawing taught us**

- **The hips decide the shape.** Six servos have to fit there, so the hips are wider and deeper than in the art, and the feet are longer.
- **The ears and hips shape the moves.** The wave leans 15° outward to clear the ears. The cup is held between hands 150 mm apart, because a narrower hold puts the forearms into the hips.
- **The hip that lifts a leg forward is the hardest worked.** Holding a leg straight out takes 80% of the servo's rated torque. The trials never ask for that, but walking or kicking would.

**In doubt.** The hips tilt 14° of the 15° they have, so play in the gears can use up the rest. A soft servo, a badly set zero and the combined worst cases still fail. Measured servos will show whether those cases are real.

**One required trial has no margin.** After a light push from the front, Kibi may take 1.0 s to stand still. It takes 0.8 s, but with half a percent less weight 1.04 s. Between those two lies a rocking in the play of the gears, and no simulation can say which way it ends. A full run now repeats every required trial at four nearby weights and lists what changes: 70 of 72 pass.

### Power

**The supply of the 25 cm Kibi is too small for this one.** `python engine/character.py power` adds up what a body needs and holds it against each supply in [power.json](power.json). If a configuration names a supply that is too small, the command fails.

| At 6 V | For seconds | At most | Where from |
| --- | ---: | ---: | --- |
| Servos in the required trials | 0.3 A | 0.6 A | simulated |
| Servos in the hard cases, when Kibi falls | 2.4 A | 3.6 A | simulated |
| A quarter on top, until a servo has been measured | 0.6 A | 0.9 A | our guess |
| Controller, two screens, motion sensor, bus board | 0.2 A | 0.7 A | makers, partly guessed |
| Kept free for a small computer in the backpack | 0.3 A | 0.9 A | our guess |
| **The supply has to give** | **3.5 A** | **6.1 A** | calculated |
| All 17 servos stalled at once | | 20 A | maker |

- **The old supply** is sold as 3.3 A. From a two-cell battery it holds about 3.6 A, or 2.9 A in a warm, closed chest.
- **With two cells, none of the three supplies we looked at passes.** The larger ones need about 1 V more than they give, and an empty battery doesn't have it.
- **With three cells, the Pololu D36V50F6 is enough** (5.5 A, US$44.95). In simulation all 18 required trials pass on it, with the battery nearly empty. It is an example, not a choice. The battery, its place and its weight would change too.
- **No supply here can feed 17 stalled servos.** So it has to limit its current, and the wires need a fuse.

Nothing here was measured. The bench test in step 2 gives the first real current, and it belongs under `measured` in `power.json`.

### Cheaper servos

Seventeen STS3032 cost CA$978. The SC09 costs a quarter as much, with half the torque. It fits at five joints without a new part. The body in the first row stays as it is for now.

| SC09 at | Servos alone | Required trials | The same at nearby weights | Hard cases | Hardest servo, of rated |
| --- | ---: | ---: | ---: | ---: | ---: |
| nowhere, all STS3032 | CA$978 | 18 of 18 | 70 of 72 | 28 of 36 | 56% |
| **neck** | CA$933 | 18 of 18 | 70 of 72 | 28 of 36 | 56% |
| elbows | CA$888 | 17 of 18 | 70 of 72 | 27 of 36 | 56% |
| **neck and elbows** | CA$844 | 17 of 18 | 71 of 72 | 27 of 36 | 56% |
| neck, elbows and knees | CA$755 | 18 of 18 | 71 of 72 | 27 of 36 | 82% |
| knees | CA$888 | 15 of 18 | 64 of 72 | 27 of 36 | 86% |
| sideways shoulders | CA$888 | 17 of 18 | 72 of 72 | 13 of 36 | 56% |
| front ankles | CA$888 | 14 of 18 | 57 of 72 | 22 of 36 | 58% |

One trial more or less means nothing here, because it can hang on half a percent of weight. Larger differences do count.

- **Ask for a better price first.** On 26 December 2026 the STS3032 cost US$40 at two shops that had none left, and [US$36.99 in stock](https://shop.babsco.com/feetech-sts3032-4-5kg-compact-smart-servo-c001) at a third. A search result showed about US$24 each from three pieces in [Feetech's own shop](https://www.alibaba.com/product-detail/_1601295537526.html), but the page itself didn't open. At that price 17 cost about CA$585, which saves more than any mix and changes nothing on the robot.
- **Neck and elbows are worth a try of their own**, once an SC09 has been on the bench. They save CA$134. With 40 g in the hand the elbow then works at up to 35% of its rated torque instead of 18%, and the hands follow the path of the cup to 2.2 mm instead of 1.7.
- **Leave the knees, sideways shoulders and ankles.** An SC09 knee works at over 80% of its rating, and Kibi also falls when the servos are soft. With SC09 shoulders the arms sag until they touch the body. The ankle needs more torque than the SC09 has.
- **The SC09 measures more coarsely**, in steps of 0.29° instead of 0.09°. Its sensor is a potentiometer rated for 100,000 cycles, and the one in the STS3032 doesn't wear. Both data sheets promise at most 0.5° of play and 50,000 cycles at a fifth of the stall torque.

All of this is simulated from data sheets. Stiffness, real play and wear are not in them.

### Hands

The character wears mittens. Since 27 December 2026 five more hands plug into the same socket. **`one` is the one to build first:** a 4.4 g servo opens its fingers or points, and springs close them, so it can never squeeze hard. `open` is a single print that needs no servo. [The comparison](hands/) says why, and what each can and cannot hold. `expressive` in [configs.json](configs.json) is Kibi with two of the moving hands.

| | with mittens | with moving hands |
| --- | ---: | ---: |
| Mass in simulation | 1,101 g | 1,131 g |
| Size, legs, arms, head | | the same. The palms sit in the same place, 150 mm apart for the cup |
| Servos | 17 STS3032, CA$978 | also 2 FS0307, CA$29 |
| Everything that is new in the hands | | about CA$83 for the pair, mostly guessed |
| Real parts that touch, also with open and pointing hands | none | none |
| Required trials | **18 of 18** | **18 of 18** |
| The same at nearby weights | 70 of 72 | 71 of 72 |
| Hard cases, of which it falls in | 28 of 36, 3 | 27 of 36, 4 |
| Quiet again after a small lean, at most | 0.7 s | 0.6 s, with firmer ankles |
| Room at the head during the wave, at least | 1.5 mm | 1.3 mm |
| Supply at 6 V, for long and at most | 3.5 A, 6.1 A | 3.4 A, 7.5 A |

**What the hands cost in balance.** The arms get heavier at their far end. With the ankles of the mitten body Kibi took 1.1 s to stand still after a 1° error at the joints, and 1.0 s is allowed. Firmer ankles bring that down to 0.6 s. With them the wave touches the head if the servos are much stiffer than we think, which does not happen with mittens. Measured servos will tell.

## What is fixed for now

- **Height.** About 35 cm from soles to the top of the head, without the bow. Anything from 32 to 38 cm is fair to test.
- **Character.** Big head, black bob, red bow, simple face on a screen, sturdy feet.
- **First two jobs.** Greet someone (notice, turn, wave) and offer them a cup.
- **Elbows.** Two shoulder joints and an elbow on each side, about 110 mm from shoulder to palm. The old arm had no elbow and could not reach a cup.

## What stays open

| Choice | Options | Start with | What settles it |
| --- | --- | --- | --- |
| Look | the concept art, chibi, middle, slim | the concept art | You look at the drawn body, or at cardboard fronts, step 1 |
| Height | 325 to 375 mm | 350 mm | The same cardboard fronts |
| Drives | Feetech servos, XL330, or [our own](../reference/inspiration.md#our-own-joint-drives) | the three Feetech servos | Bench test, step 2 |
| Shoulder | drive at the joint, or in the torso | at the joint | Loaded wave on the bust, step 3 |
| Elbow | SC09, or a stronger STS3032 | STS3032, if its price is fine with you | Play and stiffness on the bench, step 2 |
| Arm | today's servo joints, or [geared joints with a turning wrist](arms/) | today's arm on Kibi, and one geared elbow on a test stand | [Four steps on the bench](arms/first-build.md), the first one without a motor |
| Neck | turn, or turn and nod | turn, with room left for a nod | Whether people read the offer, step 3 |
| Hands | [six that plug into the same socket](hands/) | the mitten on Kibi, and the moving hand `one` on a test stand | [Five steps on the bench](hands/first-build.md), then people who see it wave, step 3 |
| Holding the cup | in a cradle, or straight between the palms | cradle | How far the new shoulder turns inward, step 3 |
| Legs | linked, six, twelve, or ten: with the servos in the joints, or [beside them with rods](legs/) | ten, the ones drawn for the character, and one knee with a rod on a test stand | [Five steps on the bench](legs/first-build.md), the first one without a motor, then steps 4 and 5 |
| Walking | yes or no | not a goal yet | Decide once Kibi stands and greets |

**The look limits the legs.** Sizing with today's servos shows how much:

| Look | Legs that sizing does not rule out at 350 mm |
| --- | --- |
| chibi | linked. Twelve is in doubt |
| middle | all four |
| slim | None is free of doubt, because a raised arm has only 0.5 mm of room under the head. With arms of 16 mm instead of 20, six and twelve are fine |

![The linked legs in three looks at 35 cm, and at 32.5 cm](looks.svg)

**Wide shoulders cost inward turn.** With shoulders 86 mm apart, the cradle needs none, and a cup straight between the palms needs 16°. At 120 mm the cradle needs 22°, and sizing rules it out. The limit we aim for is 16°, and the old shoulder reached 3°.

## Rules that keep parts swappable

1. **One plate at the waist.** The stand and every pair of legs use the same screw holes and one plug for power and data.
2. **Arms and head come off whole.** Each arm has its own plate and plug, and so does the neck.
3. **A drive has a place, not a name.** Leave room for the largest one still in the running and screw it to an adapter plate. Then our own drive can replace a servo later.
4. **One bus for each branch.** The Feetech servos can share a bus and a 6 V supply. The XL330 and our own drives need other electronics, so each is a branch of its own.
5. **Motions name body parts, not servos.** Write "right palm to this point" or "lean left". Then the same wave plays on any arm or leg.
6. **Two tested options before a final choice**, unless one fails outright.

## The steps

Steps 1, 2 and 4 don't depend on each other and can run side by side.

### 1. Pick the look

Print the [cut-out sheets](looks-to-print.pdf) at 100%, glue them to cardboard and pin on the arms. They show all three looks at 35 cm, with the arms and a 50 mm cup. For another height, scale the body pages and keep the arms and cup at 100%. At 93% Kibi is 32.5 cm tall.

- **Done when** you have picked one look and one height.
- **Cost:** paper and cardboard.

### 2. Measure the drives

Buy one SC09, one STS3032, one STS3215 and the Waveshare bus adapter, about CA$103 before tax and shipping. The STS3032 is back-ordered, so start with the other two if needed. Clamp each servo to a table with a 100 mm lever.

| Load to hold | Stands for |
| ---: | --- |
| 45 mN·m | Shoulder with the arm straight out, holding a cup |
| 145 mN·m | Linked legs standing |
| 300 mN·m, for a second | Hip while standing on one foot |
| 400 mN·m, for a second | Linked legs in a dip |

Stay below each servo's rated torque for long holds and below 60% of its stall torque for a second. Measure free play, droop, case temperature after ten minutes, current while moving and stalled, and noise. [calibrate.py](../engine/calibration/calibrate.py) works out play, delay and zero from a recording.

- **Done when** each servo has measured numbers in `parts.json`, or is ruled out. Then run all bodies again.
- **Look for:** under 1° of free play at a shoulder. The simulated 25 cm shoulder passed with 1° and failed with 1.5°.

**Side branch: two printed gears.** The geared arm stands or falls with the play of its printed gears. [Its first step](arms/first-build.md#step-1-gears-by-hand) finds out by hand for about CA$80, without a motor, while the servos travel. The same STS3032 then goes into its elbow.

**Side branch: two ball links.** The new legs stand or fall with the plastic ball links in their hips. [Their first step](legs/first-build.md#step-1-the-ball-link) hangs weights on one of them, for about CA$38 and without a motor. The same STS3032 then moves a [knee](legs/first-build.md#step-2-the-knee).

**Side branch: our own drive.** Ask for the price of one size 5 strain-wave gear and draw the smallest drive you can around it on paper. Go on only if it comes out clearly smaller than the 29 × 29 × 42 mm we guessed, or gives an arm that looks better, and you are happy with the price of six. Then build one and put it on the same lever test. The first bust doesn't wait for it.

### 3. Build the bust

Start from the drawn character on a stand: `python engine/character.py build legs=stand`. If other drives passed the bench test, swap them in first. Fit it together without power first, then power one arm, then both.

- **Shoulder.** Measure how far it turns inward. With less than 16°, Kibi needs the cradle.
- **Wave.** The arm has to come to rest within 1.5° in 0.4 s after a wave with 20 g in the hand.
- **Arm.** The [geared arm](arms/) goes onto the bust when its elbow, its wrist and then its shoulder have passed [their own bench tests](arms/first-build.md). Until then build the arm of `character`. Both take the same hands, so the order of the hand tests does not change. Start with one side: `arms.right=geared wrists.right=turn` works next to an old left arm.
- **Hands.** Put a hand on the arm only after it passed its [own bench test](hands/first-build.md). Then ask whether an open hand reads better than a mitten.
- **Cup test.** Run the [six-second offer](../reference/inspiration.md#the-six-second-offer) without sound for five people. Ask each what Kibi wants. Handing over the cup is a separate test.
- **Done when** four of the five describe an offer without a hint.

### 4. Narrow down the legs in simulation

The first runs are done. Next, in this order:

1. **Stop the rocking of linked and six.** Watch it on the page, then try the settings of the [balance controller](../engine/whole-body/host.py), a spring or damper at the ankle, and a shorter body. If nothing works, add a forward ankle joint.
2. **Give every body the same amount of tuning**, on the required trials only. Then compare the hard cases.
3. **Use the measured drives** from step 2 as soon as they exist.
4. **Try something odd.** Mix drives, or give one leg layout the joints of another. The configurations are there to be broken.

- **Done when** one or two options pass every required trial with measured drives and are worth building.

### 5. Build the legs

Draw the best option with real parts and check its fit. Print it and load it with coins, without motors. Tip the stand until the legs rock, and measure the jump. That shows the free play before any servo is at risk. The [old test plan](../reference/kibi-25cm/whole-body/measurements/) has the method. Then add power, and then the bust.

- **Done when** Kibi stands on its own feet and does the greeting and the offer.
- If two options are close, build the one with fewer servos first.

### 6. Settle the design

Freeze the design when all of these are true.

- Every row in the open table was settled by a test or by you.
- Greeting and offer both work ten times in a row on Kibi's own feet, with no hands helping.
- No servo is still getting hotter after ten minutes of use.
- A shoulder or knee drive can be swapped without breaking a part.

Leave polished shells, a custom circuit board and paint until then.

## What would change the plan

| If this happens | Then |
| --- | --- |
| Feetech servos are too loose, loud or hot | Move to the XL330 and Microban's layout, or push our own drive forward. The XL330 is sold out until the end of February 2027 |
| People don't read the offer | Try the nod and slower timing before adding arm joints |
| No legs pass the trials | Try bigger feet, then 325 mm, then a wider stance |
| A measurement and the simulation disagree | Fix the model first, and run the benchmark, before choosing anything with it |
| Printed gears wobble, squeak or break | Try PA12 gears once. Then build the elbow with a string, or stay with today's arm and leave out the turning wrist |
| Kibi gets heavier than its estimate | Weigh every part, update the numbers and look at the knees first |
| Power dips when several servos move | Compare the measured current with the [power table](#power), then name a larger supply |

## What to do first

Open the 3D page of the character and say what you would change. Order the test servos the same day, so they can travel in the meantime. Then print one elbow around the first real servo.
