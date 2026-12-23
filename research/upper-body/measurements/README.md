# The first physical measurement

**Question.** With its drive locked, how far does B2's hand sit from its drawn place, fore and aft, compared with A2's?

This is the measurement most likely to change the recommendation. The simulation gives both designs the same 1 mm allowance and leaves out flex in the printed yoke and fork. B2's yoke is about three times longer, so it can bend more. If its hand drifts 1.3 mm while A2 stays within 1 mm, the ranking flips to A2.

This page is a plan. No fixture has been made and no reading exists. Nothing in it needs power.

## Fixture

1. Print one right shoulder of each design, the arm, the neck and the head shell from the STEP files. Use the real bearings, shafts and gears. Replace each servo with a printed block of the same outline whose output cannot turn.
2. Clamp the torso cassette to a flat plate. The head sits on a pin at the yaw axis with stops at 0° and ±26°.
3. Set zero with a 2 mm pin through the fork or cradle, 10 mm from the axis. The arm hangs straight down when the pin slides in freely. Photograph this before and after each series. If the two photographs differ by more than 0.05 mm, repeat the series.
4. Hold the arm at 120° with a second pinned stop.

## Camera

Fix a phone about 25 cm away, looking along the raised arm's X axis, so that fore/aft and height are both visible. Glue four printed crosses to the hand and four to a bracket on the torso plate that ends in the same plane. Put a steel ruler in that plane for scale. Lock focus and exposure. Do not move the phone between readings.

## Readings

| Step | Reading | Repeats |
| --- | --- | ---: |
| 1 | Hand position with no push, for each shoulder | 10, with the pin removed and replaced each time |
| 2 | Hand position with a 5 g push forward, then 5 g back | 10 pairs |
| 3 | The same with 20 g | 5 pairs |
| 4 | Head gap at 120° with the head at +26° and −26°, by feeler gauge | 5 each |
| 5 | Backlash of A2's miter pair at the hand, by lifting and releasing the arm | 10 |

A 5 g push is about twice the sideways share of a 20 g load during the greeting, where the arm leans 6° forward. The figure to compare is the largest distance from the drawn position in step 2.

**Uncertainty needed.** The two outcomes are 0.3 mm apart. The expanded uncertainty (k = 2) of each hand position must be 0.1 mm or better. At 25 cm a 12-megapixel phone resolves about 0.03 mm per pixel over a 12 cm field, so repeatability and scale will dominate. Check one position with a dial gauge. If 0.1 mm cannot be reached, the result is unresolved.

## Predictions

| Quantity | Prediction | What would disprove it |
| --- | --- | --- |
| **B2 hand drift with a 5 g push** | **within 1.0 mm** | **Above 1.3 mm while A2 stays within 1.0 mm. The rules then pick A2.** |
| Head gap at 120° and 26°, either design | 6.0 mm at drawn size, 4.0 mm with the worst sizes | Below 3.3 mm. B2's margin is then gone, and the shared head and arm need new dimensions. |
| A2 backlash at the hand | up to 1.2 mm with gears shimmed to 0.05 mm | Above 1.4 mm. A2 then misses the overshoot limit in simulation. |

Raising the head edge by 1 mm adds 0.8 mm to that head gap. An extra degree of raise removes 0.6 mm, a degree of head turn 0.3 mm, and 1 mm of fore/aft drift 0.2 mm.

## Recording

Copy `template.csv` to a new dated file and keep the original photographs with it. Readings stay in this folder. The simulation never reads it, and simulated or invented values must not be added here.

**After this.** The next unknown is how the STS3032 responds with the arm attached, because its inertia and friction are provisional. That needs power and is outside this study.
