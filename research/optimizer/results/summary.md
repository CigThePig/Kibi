## Yes, in this model Kibi can turn and wave together.

A cut 4 mm deep and 8 mm wide under each side of the head keeps at least 1.66 mm between the head and arm in every tested error case, on the original wave and an unseen one. The target is 1 mm.

Smallest gap in mm across every error case. Negative values are overlap.

|Role|Shape|Delay|Nominal|Worst|Lower bound|Unseen gesture|Evidence|
|---|---|---:|---:|---:|---:|---:|---|
|Baseline|no shape change|0 ms|1.15|−1.09|−1.092|−1.31|fails in this model|
|Recommended / Shape alone, no delay / Fastest|4 mm cut|0 ms|4.41|1.91|1.907|1.67|supported in this model|
|Nearest failure|2 mm cut|0 ms|2.78|0.29|0.286|0.06|fails in this model|
|Timing alone / Least modified|no shape change|200 ms|3.83|1.04|1.032|0.19|fails in this model|
|Largest margin|6 mm cut, head 1 mm higher, shoulders 2 mm further out each side|270 ms|11.18|8.62|8.611|7.97|supported in this model|
|Runner-up|2 mm cut, head 1 mm higher|0 ms|3.59|1.10|1.096|0.87|fails in this model|

The schedule puts the leading head peak +0 ms from the arm peak on the synthetic replay and −90 ms on the prediction, where the arm stays within 0.5° of its peak from 0.28 to 0.53 s.

- Without a change, the head and arm overlap by 1.09 mm at 0.44 s when both peak together.
- Timing alone needs a 200 ms delay under the same checks. On the unseen gesture it keeps 0.19 mm and fails.
- 39 of 100 shapes pass the original wave with no delay. This one uses 2 grid steps of change.
- 2048 mm³ leaves the underside of the head, half on each side. What sits behind it is unknown.
- Height, shoulder span, reach, turn angle and gesture speed stay the same.
- 2 mm cut at 0 ms leaves 0.29 mm. It misses the target by 0.71 mm.
- With nothing else changed, the cut must be about 2.9 mm deep to pass the first wave with no delay and 3.2 mm for the unseen gesture.
- An arm 1.0° higher than every tested case would use up the remaining margin. That is a peak near 124°.
- The model never lets the arm drift forward or back. About 2.4 mm of drift would also use it up.
- On the unseen gesture this design keeps 1.67 mm and passes.

**Full run.** 2800 candidates, 1660 pass, 1137 fail, 3 unresolved. 1,002,400 stress replays counted separately from 5,600 nominal replays. 72 s.

External engines: mujoco, cadquery, mango.

On the original wave, every delay from 0 to 270 ms stays above 1.90 mm with the declared errors included.

On the unseen gesture, every delay from 0 to 270 ms stays above 1.66 mm with the declared errors included.

Synthetic motion and passive geometry only. Physical clearance is unknown.
