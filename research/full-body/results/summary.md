# Which legs for Kibi?

**L2-SC09 comes first in the declared order.** Two-servo legs, budget servos.

Simulation only. Code ba14c35d12db, MuJoCo 3.3.7, 9 dated changes to the experiment since it was written.

## Side by side

|  | L2-SC09 | L2-SC09+STS | L2-STS | L10-SC09 | L10-SC09+STS | L10-STS |
|---|---:|---:|---:|---:|---:|---:|
| Verdict | feasible | out | feasible | feasible | out | out |
| Motors, legs / whole | 2 / 7 | 2 / 7 | 2 / 7 | 10 / 15 | 10 / 15 | 10 / 15 |
| Mass | 334 g | 342 g | 350 g | 473 g | 504 g | 552 g |
| Foot | 48 × 24 mm | 48 × 24 mm | 48 × 24 mm | 50 × 31 mm | 50 × 31 mm | 53 × 31 mm |
| Centre of mass height | 136 mm | 134 mm | 133 mm | 107 mm | 103 mm | 98 mm |
| Legs, parts | CA$70 | CA$117 | CA$165 | CA$188 | CA$379 | CA$667 |
| Whole robot, landed | CA$906 (512–1248) | CA$959 (540–1282) | CA$1012 (568–1316) | CA$1036 (624–1575) | CA$1247 (736–1713) | CA$1563 (904–1920) |
| Drawn parts | fits | fits | fits | fits | does not fit | does not fit |
| Required trials | 26/26 | 25/26 | 26/26 | 26/26 | 21/26 | 21/26 |
| Hard cases | 17/20 | 18/20 | 17/20 | 16/20 | 0/20 | 0/20 |
| Fresh cases passed | 31/40 | 31/40 | 34/40 | 8/40 | 0/40 | 0/40 |
| Fresh cases standing | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 | 40/40 |
| First push that knocks it over, corrected / not | 100 / 100 | 100 / 100 | 100 / 100 | 150 / 150 | 150 / 150 | over 150 / over 150 |
| Quiet within 1 s after pushes up to, corrected / not | 40 / 60 | 60 / 60 | 60 / 60 | 100 / 120 | 100 / 120 | 150 / 150 |
| Electrical input, servos only, greeting | 0.50 W | 0.38 W | 0.36 W | 1.42 W | 0.96 W | 0.91 W |
| Mechanical output of the servos, greeting | 0.006 W | 0.006 W | 0.007 W | 0.013 W | 0.014 W | 0.015 W |
| Peak supply current | 0.26 A | 0.15 A | 0.15 A | 0.44 A | 0.27 A | 0.27 A |
| Hand wobble while waving | 1.9 mm | 1.9 mm | 1.9 mm | 1.4 mm | 1.2 mm | 1.3 mm |
| Hardest worked motor, 10 mm bend | 76% of rated | 39% of rated | 40% of rated | 45% of rated | 22% of rated | 25% of rated |

Pushes are in mN·s, in the weakest of eight directions, with and without the balance correction. Landed means parts, shipping and tax, expected with low and high. A nominal pass uses assumed play and friction.

## What fails

| Design | Trial or case | What went wrong | Trace |
|---|---|---|---|
| L2-SC09 | contents right | uneven load at the end 10% | `traces/L2-SC09/adverse-contents-right.npz` |
| L2-SC09 | worst forward | tilt at rest 3.78°; movement at rest 3.66 mm/s; settling time never; arm and head tracking 3.82°; arm settling time 4.40 s | `traces/L2-SC09/adverse-worst-forward.npz` |
| L2-SC09 | worst sideways | arm and head tracking 4.41°; arm settling time never; uneven load at the end 13% | `traces/L2-SC09/adverse-worst-sideways.npz` |
| L2-SC09+STS | stand, leaning left | settling time 1.43 s | `traces/L2-SC09+STS/required-stand-leaning-left.npz` |
| L2-SC09+STS | worst forward | tilt at rest 3.79°; movement at rest 3.56 mm/s; settling time never; arm and head tracking 3.79°; arm settling time 4.36 s | `traces/L2-SC09+STS/adverse-worst-forward.npz` |
| L2-SC09+STS | worst sideways | arm and head tracking 4.36°; arm settling time never; uneven load at the end 11% | `traces/L2-SC09+STS/adverse-worst-sideways.npz` |
| L2-STS | worst forward | tilt at rest 3.50°; movement at rest 3.44 mm/s; settling time 1.00 s; arm and head tracking 3.79°; arm settling time 4.36 s | `traces/L2-STS/adverse-worst-forward.npz` |
| L2-STS | worst sideways | arm and head tracking 4.35°; arm settling time never; uneven load at the end 12% | `traces/L2-STS/adverse-worst-sideways.npz` |
| L2-STS | worst lively | load on the favoured foot 49% | `traces/L2-STS/adverse-worst-lively.npz` |
| L10-SC09 | soft servo | torso off its request 7.30° | `traces/L10-SC09/adverse-soft-servo.npz` |
| L10-SC09 | zeroed badly | load on the favoured foot 43%; uneven load at the end 24% | `traces/L10-SC09/adverse-zeroed-badly.npz` |
| L10-SC09 | worst forward | falls at 8.8 s | `traces/L10-SC09/adverse-worst-forward.npz` |
| L10-SC09 | worst sideways | falls at 2.6 s | `traces/L10-SC09/adverse-worst-sideways.npz` |
| L10-SC09+STS | stand, leaning forward | settling time 1.42 s | `traces/L10-SC09+STS/required-stand-leaning-forward.npz` |
| L10-SC09+STS | shift, bend | contact between left arm and left thigh, right arm and right thigh | `traces/L10-SC09+STS/required-shift.npz` |
| L10-SC09+STS | hello, 0 g, hello, 20 g | contact between right arm and right thigh | `traces/L10-SC09+STS/required-hello-0-g.npz` |
| L10-SC09+STS | 16 of them, first nominal | contact between right arm and right thigh | `traces/L10-SC09+STS/adverse-nominal.npz` |
| L10-SC09+STS | zeroed badly | contact between right arm and right thigh; load on the favoured foot 44%; uneven load at the end 23% | `traces/L10-SC09+STS/adverse-zeroed-badly.npz` |
| L10-SC09+STS | worst forward | contact between right arm and right thigh; arm and head tracking 3.81°; arm settling time 2.70 s; load on the favoured foot 53% | `traces/L10-SC09+STS/adverse-worst-forward.npz` |
| L10-SC09+STS | worst sideways | contact between right arm and right thigh; torso off its request 9.00°; movement at rest 3.02 mm/s; settling time never; arm and head tracking 4.39°; arm settling time 3.06 s; depth reached 22%; height lost at the end 2.37 mm | `traces/L10-SC09+STS/adverse-worst-sideways.npz` |
| L10-SC09+STS | worst lively | contact between left arm and left thigh, right arm and right thigh | `traces/L10-SC09+STS/adverse-worst-lively.npz` |
| L10-STS | stand, leaning forward | settling time 1.09 s | `traces/L10-STS/required-stand-leaning-forward.npz` |
| L10-STS | shift, bend | contact between left arm and left thigh, right arm and right thigh | `traces/L10-STS/required-shift.npz` |
| L10-STS | hello, 0 g, hello, 20 g | contact between right arm and right thigh | `traces/L10-STS/required-hello-0-g.npz` |
| L10-STS | 16 of them, first nominal | contact between right arm and right thigh | `traces/L10-STS/adverse-nominal.npz` |
| L10-STS | zeroed badly | contact between right arm and right thigh; load on the favoured foot 40%; uneven load at the end 26% | `traces/L10-STS/adverse-zeroed-badly.npz` |
| L10-STS | worst forward | contact between right arm and right thigh; arm and head tracking 3.81°; arm settling time 2.82 s; load on the favoured foot 48%; uneven load at the end 11% | `traces/L10-STS/adverse-worst-forward.npz` |
| L10-STS | worst sideways | contact between right arm and right thigh; torso off its request 9.26°; arm and head tracking 4.40°; arm settling time 2.92 s; depth reached 28%; height lost at the end 2.40 mm | `traces/L10-STS/adverse-worst-sideways.npz` |
| L10-STS | worst lively | contact between left arm and left thigh, right arm and right thigh | `traces/L10-STS/adverse-worst-lively.npz` |
| L10-SC09+STS | drawn parts | left hand and left hip block overlap by 7.8 mm³; right hand and right hip block overlap by 7.8 mm³ |  |
| L10-STS | drawn parts | left hand and left hip block overlap by 7.8 mm³; right hand and right hip block overlap by 7.8 mm³ |  |

## Fresh random cases

40 greetings with every uncertainty, the hand load and a push of up to 20 mN·s drawn at random. The seed is the checksum of frozen.json (2276512515), so nobody could choose the cases.

| Design | Passed | Stayed up | Limits missed while standing |
|---|---|---|---|
| L2-SC09 | 31/40 | 40/40 | settling time 6×; uneven load at the end 2×; arm settling time 1× |
| L2-SC09+STS | 31/40 | 40/40 | settling time 6×; uneven load at the end 2×; arm settling time 1× |
| L2-STS | 34/40 | 40/40 | settling time 4×; arm settling time 1×; load on the favoured foot 1×; uneven load at the end 1× |
| L10-SC09 | 8/40 | 40/40 | uneven load at the end 24×; load on the favoured foot 17×; torso off its request 15×; depth reached 7×; height lost at the end 2×; arm settling time 1×; movement at rest 1×; settling time 1× |
| L10-SC09+STS | 0/40 | 40/40 | unwanted contacts 40×; uneven load at the end 20×; load on the favoured foot 14×; torso off its request 5×; depth reached 3×; arm settling time 1× |
| L10-STS | 0/40 | 40/40 | unwanted contacts 40×; uneven load at the end 28×; load on the favoured foot 16×; torso off its request 5×; depth reached 3×; movement at rest 1×; settling time 1×; foot slip 1×; arm settling time 1× |

## Where the greeting stops working

One setting at a time on the greeting with 20 g, everything else nominal. Values beyond the declared ranges look for the edge and do not count in any verdict.

| One change at a time | L2-SC09 | L10-SC09 |
|---|---|---|
| Play in the two-servo feet, total (°) | passes at every value from 0.2 to 5 | no such joint |
| Gear play in every servo, total (°) | passes to 1.5, fails at 2.5 | passes to 1.5, fails at 2.5 |
| Servo stiffness (× nominal) | passes down to 0.35, fails at 0.25 | passes down to 1, fails at 0.5 |
| Mass of everything (× nominal) | passes at every value from 0.9 to 1.6 | passes at every value from 0.9 to 1.6 |
| Floor friction | passes at every value from 0.1 to 0.7 | passes at every value from 0.1 to 0.7 |
| Command delay (ms) | passes to 40, fails at 60 | passes to 40, fails at 60 |
| Supply (V) | passes at every value from 3.5 to 6 | passes at every value from 3.5 to 6 |

## Balance correction off

|  | L2-SC09 | L2-SC09+STS | L2-STS | L10-SC09 | L10-SC09+STS | L10-STS |
|---|---:|---:|---:|---:|---:|---:|
| Hard cases passed with correction | 17/20 | 18/20 | 17/20 | 16/20 | 0/20 | 0/20 |
| Hard cases passed without | 11/20 | 4/20 | 11/20 | 12/20 | 2/20 | 0/20 |

## Reaching forward with a weight

The first limit met as the weight in the raised hand grows.

| Design | First limit | At |
|---|---|---|
| L2-SC09 | tips over | 150 g |
| L2-SC09+STS | tips over | 150 g |
| L2-STS | tips over | 150 g |
| L10-SC09 | tips over | 150 g |
| L10-SC09+STS | leans more than 5 deg | 150 g |
| L10-STS | tips over | 300 g |

## Does the simulation itself hold up?

| Design | Floor force / weight | Centre of mass, CAD against physics | Holding torque, hand calculation against physics | Tilt change, finer steps or other contact | Within the declared change |
|---|---:|---:|---:|---:|---:|
| L2-SC09 | 3.279 / 3.279 N | 0.003 mm | 0.02 mN·m | 0.16° | yes |
| L2-SC09+STS | 3.355 / 3.355 N | 0.003 mm | 0.02 mN·m | 0.09° | yes |
| L2-STS | 3.431 / 3.431 N | 0.002 mm | 0.02 mN·m | 0.08° | yes |
| L10-SC09 | 4.635 / 4.635 N | 0.002 mm | 0.57 mN·m | 0.01° | yes |
| L10-SC09+STS | 4.940 / 4.940 N | 0.002 mm | 0.65 mN·m | 0.05° | yes |
| L10-STS | 5.413 / 5.413 N | 0.002 mm | 0.61 mN·m | 0.01° | yes |
