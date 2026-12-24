# First test: do the unpowered legs hold still?

**Print the two-servo legs with stand-in servos, load them with coins and tip the stand back until Kibi rocks.** The test needs no motor and no electronics. Nothing has been printed or measured yet, so every number here comes from the simulation.

![Pointer against tilt for three amounts of free play](../results/first-test.svg)

The recommendation rests on small, loose joints. The simulated feet have 0.8° of play, a guess based on 0.05 mm of clearance around each pin. Kibi's weight sits in front of the ankles, so gravity rests the legs against one end of that play. Tipping the stand back moves the weight behind the ankles, and the pointer jumps by the size of the play.

## What to make

The printable files are in the *workshop* folder of the full run. They follow the same measurements the simulation uses.

- The two-servo legs, `print-L2-SC09`. Follow the [assembly order](../results/assembly.md).
- Two stand-in SC09 servos: case, output and clamp disc. One M2 × 30 mm screw and nut lock each output. They have the real case, tabs and horn position.
- The stand base, two scale posts and the coin cup, which bolts to the waist yoke in place of the torso.
- 38 CA$2 coins for the load, plus about eight more as shims. They put 281 g at the height of the upper body's centre.

Printed at home, the parts and one small hardware order come to about **CA$32**. With a print service, expect about CA$116. That excludes a printer, tools and the coins ([breakdown](../results/first-experiment.csv)).

## Do it

1. Weigh the legs, the cup and the coins. Measure five pins and their holes with calipers.
2. Set the squat output so the top of the waist yoke is 83 mm above the pocket floor, and the waist output so the yoke is level. Tighten both screws. Stand the legs in the foot pockets. Load the coins. Check with paper that both soles sit flat.
3. Note where the pointer sits on the scale **behind** Kibi. Photograph every reading square to the scale.
4. Slide CA$2 coins under the front edge of the base, one at a time. Each adds about 0.95°. Hold a hand behind the cup, because a loose build will fall.
5. Record the coin that makes Kibi rock back, and the pointer just before and just after. Remove the coins one at a time and record when Kibi rocks home.
6. Repeat ten times. Lift and replace the legs between repeats.
7. On the level stand, read the scale **beside** Kibi. Push the cup lightly to each side with a 5 g weight on a thread. The reading should move less than 2 mm in total, because both flat feet lock the legs sideways.

## What to expect

| | Prediction | Range covered by the simulation |
| --- | ---: | ---: |
| Jump when Kibi rocks back | 2.7 mm | 1.4 to 5.4 mm |
| Tilt when Kibi rocks | 4.75°, the fifth coin | 4.5 to 5.0° |
| Free play it implies | 0.8° | 0.4 to 1.6° |

Divide the jump by 3.4 mm to get the play in degrees. Gear play in a real servo comes on top and gets its own test.

## What would change the plan

THRESHOLDS

## Then one powered servo

If the legs pass, buy one SC09 and the bench adapter, about CA$20 before shipping. Clamp the servo to a table with the trimmed horn on a 100 mm lever. Measure its play, its droop under 26 and 86 mN·m, and its case temperature after ten minutes at 26 mN·m. The squat joint needs 26 mN·m to stand and 86 mN·m at the bottom of a 10 mm bend, against a rating of 73.5 mN·m. If it overheats or droops by more than 3°, use the STS3032 in the squat joint. That costs about CA$45 more.

Copy [template.csv](template.csv) to a dated file and keep the photographs. Leave unmeasured fields empty. Simulated numbers never go in that file. The [upper-body plan](../../upper-body/measurements/) uses the same rule and its own stand-ins for the shoulders.
