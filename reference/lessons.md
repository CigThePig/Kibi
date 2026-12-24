# What the 25 cm studies taught us

Three rounds of studies in December 2026 worked on a 250 mm Kibi. The target is now about 350 mm. This page keeps what still helps, and adds what the first 350 mm runs taught us. It was all simulation and calculation, and no part was ever built.

The studies themselves are in [kibi-25cm](kibi-25cm/), and the [engine](../engine/) can run them again.

## Still useful

### Arms and head

- **The head limits the wave.** With a straight arm, the gap to the lower corner of the head is `h·sin(raise) + d·cos(raise) − r`. Here h is how far the head's lower edge sits above the shoulder, d how far the head reaches past it, and r the arm's radius.
- **Turning the head uses up that gap.** A 26° turn swung the back corner of the head out by about 9 mm, over the raised arm. Cutting that corner by 4 mm fixed it. Delaying the turn did not fix it for every gesture.
- **Free play spoils the end of a wave.** The shoulder with its servo at the joint passed with 1° of play and failed with 1.5°. The version driven from the torso through gears was lighter to move but never settled in time, so it lost.
- **Longer arms make play look worse.** At 110 mm, 1° moves the hand 1.9 mm.
- **Clamp the arm to the servo shaft.** The simulated winner assumed a clamped hub with no slip. That still has to be shown on a real part.
- **Plan the motion ahead.** Ease in and out of each move and send commands about 20 ms early. Both redesigned shoulders that did this followed their paths far better, though other parts changed too.
- **Reaching a cup needs an elbow and about 110 mm of arm.** To hold a 50 mm cup straight between the palms, the shoulders also have to turn 16° inward. A cradle with grips 90 mm apart avoids that. Turning a small crank, like Hina's coffee mill, would need at least 100 mm of arm.
- **Don't save on the elbow.** The elbow servo is the cheapest one in the 350 mm Kibi, and most of the failed offers came from it.

### Legs and balance

- **Two leg servos can be enough to greet.** One leans the body from foot to foot and one bends both knees. Such legs cannot step or correct a forward fall.
- **More joints add up more errors.** Ten-servo legs took harder pushes but passed only 8 of 40 random cases, against 31 for two servos. The main cause was joints zeroed about half a degree off. Plan a way to set zero exactly, such as pins.
- **Check resting hands against the hips.** Stronger leg servos made the thighs wider, and the hanging arms hit them.
- **A battery up to 60 g hardly changes tipping.** Height and foot length matter far more.
- **Legs without a forward ankle joint rock for a long time.** At 350 mm, the linked and the six-servo legs need more than 2 s to come to rest after being set down leaning 2° forward or back. A longer foot hardly helps, and 300 mm of height helps a little. The ten-servo legs, which can push back at the ankle, take 0.8 s.
- **Hip spacing pulls two ways.** Hips further apart load the sideways joints more and put the thighs in the way of the hanging hands. At 350 mm, Microban's 72 mm was too much for the XL330.
- **Keep commands quick and gears tight.** The full-body greeting passed with a 40 ms delay and failed with 60. It passed with 1.5° of gear play in every servo and failed with 2.5°.
- **Test the legs unpowered first.** Load them, tip the stand until they rock and measure how far the top jumps. The jump shows the free play.

### Ways of testing

- **Write the rules first.** Commit trials, limits and the ranking before tuning. Keep one gesture unseen until the end. One fix passed the known wave and failed the unseen one.
- **Break something on purpose.** Reverse a joint, drop a mass or add a collision, and check that the test notices. Once a test arm only spun about its own length, and a tight pose looked clear by 13 mm.
- **Look between the frames.** A collision can fall between two samples.
- **Physics engines fill holes.** By default MuJoCo wraps a mesh in its outer hull, so a ring has no hole. Use simple blocks.
- **Set the start once.** Correcting the pose during a run hides falls and drift.
- **Keep measured, published, calculated and simulated numbers apart.** Never write a simulated value into a measurement sheet.
- **A green check means that the calculation finished.** It doesn't mean that the design passed.

- **Test both ends of every guess.** The heavier body is not always the worse one. With 56 mm feet, the linked legs tip at 6.5° or more if Kibi is heavy and at 6.2° if it is light. A tool that only tried the heavy one saw no problem.
- **A joint that was never drawn is not a fact.** Hold every pose against a limit, and say whether that limit was measured, drawn or wished for.
- **Let two methods check each other.** The sizing sheet and the simulator now weigh and load the same body separately. The first comparison showed that the sheet charged the knees for the weight of the feet, and so asked up to a third too much of them.
- **Ask for room, not only for angle.** Sizing said that a slim Kibi can raise its arm far enough. In simulation the arm touched the head, because the chin sits 0.5 mm above it. Sizing now asks for the gap as well.
- **One hard case more or less can be rounding.** GitHub's processor passed a greeting that failed on ours, with the same model. Changing the mass by a few parts in a billion flips it as well. At 35 cm, 1 of 256 trials did the same. So a difference of one hard case means nothing.
- **Check the distance function too.** MuJoCo 3.3.7 reported two boxes 59 mm apart as touching. Clearances now come from our own exact code, with that case as a test.

### Parts and prices

Read in December 2026, for one piece, before tax and shipping. Servos are in [parts.json](../design/parts.json).

| Part | Price | Note |
| --- | ---: | --- |
| [Waveshare ESP32-S3-Zero](https://www.waveshare.com/esp32-s3-zero.htm) | US$5.49 | Controller. Fast enough for 100 commands a second |
| [Adafruit LSM6DSOX](https://www.adafruit.com/product/4438) | US$11.95 | Motion sensor for balance |
| [Waveshare 2 inch LCD](https://www.waveshare.com/2inch-lcd-module.htm) | US$10.99 | Face, 58 × 35 mm |
| [Waveshare Bus Servo Adapter (A)](https://www.waveshare.com/bus-servo-adapter-a.htm) | US$4.99 | 42 × 33 mm. Too big for the old torso, so check it again |
| [Pololu D30V30F6](https://www.pololu.com/product/4893) | US$44.95 | 6 V at 3.3 A. Too weak for several STS3215s at once |

The 25 cm robot came to about CA$906, and CA$247 of that was shipping and tax. Order from few shops.

## Has to be done again at 35 cm

- Which legs. The old knee servo is now too weak to stand. The first simulations are in the [plan](../design/plan.md).
- Servo sizes, battery and power supply.
- Head clearance, with the real head and a bent elbow.
- All CAD, print files and assembly steps.
- The total price.

## Open again, because 25 cm was too small for them

- Larger servos in the legs. The XL330 didn't fit side by side, and STS3032 legs were so wide that the hands hit them.
- The ready-made servo adapter and a bigger battery.

Six-servo legs were held in reserve before and now join the comparison.

## Dropped

- **A motor nested inside a larger one at the shoulder.** The arm would cut through the outer motor for 19° of its travel. The check is in [nested.py](../engine/shoulder/nested.py), in case someone finds a better layout. Other [drives of our own](inspiration.md#our-own-joint-drives) stay open.
- **Hobby servos without feedback, such as the MG90S.** They cannot report position, load or heat.
- **Legs without knees, with three servos, or with a loose sideways joint.** They could not dip, added links without a gain, or had nothing to hold the body upright sideways.
