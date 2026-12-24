# Can Kibi offer someone a cup?

**Start with a 350 mm mock-up and a 325 mm alternative, both with 110 mm arms, elbows and a detachable cradle.** Keep Kibi's face and bow. Test whether someone can tell the cup is for them before adding speech. The 250 mm [greeting study](../) remains the control. Its motor choice, cost and balance scores apply only to that build.

[Illustrated research report](Kibi-Research.html?raw=1) · [Inputs](study.json) · [Calculated results](screen.json) · [Source archive](sources.csv)

## The extra joint alone doesn't solve it

At 350 mm with the shoulder spacing estimated from Hina, a direct hold at full extension would need **7.3° inward** per side. B2 permits just **3°**. Two grips 90 mm apart change that to **1.4° outward**. Both sizes can follow the cradle's requested path in the joint model.

![Plan view at 350 mm with 110 mm arms. The direct hold exceeds the shoulder stop. Wider grips bring both arms within range.](grips.svg)

The first reach estimate used points at the sides of a 50 mm cup, starting 45 mm forward. That puts the back of the cup 2 mm inside the B2 torso envelope. The revised trial starts at 55 mm, leaving 8 mm at the torso, and ends at 90 mm. The cup stays 35 mm below the shoulders. With the same revised start and a 7 mm hand radius from the B2 arm envelope, the center spacing for direct contact is 64 mm. In all four arm layouts, **0 of 36** whole-millimetre positions meet the joint limits there. The 90 mm cradle passes **36 of 36**. The drawing shows requested positions, including the infeasible one in red.

These are point targets on one positive-flexion elbow branch. Pitch turns the shoulder carrier, the carried side joint angles the upper arm and an added hinge bends the elbow. The study moves the shoulder pivots to match the projected proportions and retains B2's axes and limits. It assumes no wrist or arm twist. A different hand, joint order or shoulder geometry could change the result. Palm orientation, the cup's full swept volume, contact, grip and release remain open.

## Where the size range comes from

Mujaki's [RF09 notes](https://web.archive.org/web/20090627013209/http://clockwork.shikisokuzekuu.net:80/HINA.html) describe a 360 mm, 1.1 kg character with 21 axes. The [filming diary](https://web.archive.org/web/20090621222315/http://mujaki.blog.shinobi.jp/) explains the taught poses, ties, compliant wrist and cuts. The [smaller redesign](https://web.archive.org/web/20100212175042/http://mujaki.blog.shinobi.jp/) targeted 250 then 220 mm and encountered shoulder space and cable slack problems. The available records do not confirm a working successor at those sizes.

The [manual landmarks](landmarks.csv) give a crown-to-sole height of 900 pixels and a projected arm chain of 292.4 pixels. Counting the antenna tips instead gives 944 pixels. These are perspective-dependent estimates from one view. The head and shoulders are also part of the choice. A 110 mm arm occupies 44% of a 250 mm body and 31% of a 350 mm one. The baseline's 70 mm arm has no elbow.

| Crown height | Photo arm | Crank samples | Spare radial reach at crank / cup | Both tasks in sensitivity cases |
| --- | ---: | ---: | ---: | ---: |
| 250 mm | 81 mm | 176/360 | −18.1 / −15.8 mm | 0/18 |
| 300 mm | 97 mm | 303/360 | −2.0 / −0.2 mm | 4/18 |
| 325 mm | 106 mm | 360/360 | +6.1 / +7.5 mm | 16/18 |
| 350 mm | 114 mm | 360/360 | +14.2 / +15.1 mm | 18/18 |

This first screen checks **cup distance only** and a vertical crank of radius 20 mm centered 75 mm forward and 25 mm down. It uses 10–135° elbow flexion and −20–135° shoulder pitch. Each height gets three arm factors (95%, 100%, 105%), two shoulder spans (photo and Microban's 101 mm) and three crank depths (70, 75, 80 mm). All 18 are deliberate cases, not odds of success. The same 110 mm arm passes all 18 radial and crank cases at every height. Simply scaling Kibi's arm to 98 mm at 350 mm and granting it an elbow still misses the crank.

## What the legs would have to support

At full extension with **the same 110 mm arms**, how much extra forward tilt would put the center of mass over the toes?

| SC09 legs | Height | Center of mass above floor | Distance behind toe | Static forward tip angle |
| --- | ---: | ---: | ---: | ---: |
| Two servos | 325 mm | 197.9 mm | 13.3 mm | 3.84° |
| Two servos | 350 mm | 220.0 mm | 13.3 mm | 3.46° |
| Ten servos | 325 mm | 162.5 mm | 16.3 mm | 5.73° |
| Ten servos | 350 mm | 180.5 mm | 16.3 mm | 5.16° |

This isolates height using a **massless spacer** above the unchanged legs. The CAD mass table supplies the head, torso, shoulder carriers and lower links. The calculation removes both straight arms, adds two uniform 40 g articulated arms including elbow allowances, and counts 20 g once for the empty cup and cradle together. It computes atan2(distance behind toe, center height) at the first full-extension pose. Feet are flat and the body is rigid. This is a static sensitivity estimate. Added structure, joint play, friction, flex and motion can change it. The ten-servo layout has more forward margin here. The two-servo layout still wins the independent 250 mm greeting ranking.

Before choosing legs for the larger Kibi, model the actual extended structure, elbow drives, bow and cables. Rerun both layouts through the existing free-base greeting, contact, push, settling and cost checks. Measure remaining unknowns including heat and backlash. Keep the original 1° and 1.5° B2 slack cases.

## What makes the gesture readable

- **Hina gives the movement a purpose.** Turn toward the recipient, offer the cup, wait. Try a light passive bow that settles after the head stops. Keep the heavy electronics lower if packaging allows. Compare the [coffee scene notes](coffee.csv) with the [live performance](https://robot.watch.impress.co.jp/docs/news/304342.html). The former uses about one preview per second. The latter has [465 frame measurements](stage.csv) of projected width. Neither provides joint telemetry.
- **[Microban](https://github.com/Rhoban/microban)** demonstrates two shoulder axes and one elbow per arm at roughly 300 mm. Its [simulator](https://github.com/Rhoban/microban_sim) illustrates how to calibrate drive dynamics and sensor delay. Measure Kibi's own servos. The model's 819 g and 101 mm pivot span are references only.
- **[MiniLoong / Qinglong Mini / RL-Boy](https://github.com/loongOpen/MiniLoong)** separates upper-body demonstration from walking control. Keep a replayable upper-body request independent of which legs support it. Its 800 mm build, motors and policy weights are outside this comparison.

The six-second request starts with the prop already secured. Head motion leads the arms by 250 ms. Extend from 1 to 2.5 s, wait two seconds and draw back by 6 s. The two hands are checked independently at 100 Hz. In a later silent A/B test, compare simultaneous motion with the head lead. Ask five viewers what they think Kibi wants them to do. Four unprompted descriptions of an offer would justify a second round. Record attachments and interventions. Test an actual handover separately. No viewer trial or hardware test has run.

## Reproduce

Use the [full-body dependencies](../requirements.txt). From the repository root run

```sh
python research/full-body/offer.py runs/offer
python -m unittest discover -s research/full-body -p test_offer.py
```

In the Full body comparison workflow, look inside the artifact's `offer/` directory. The output includes the 216 sensitivity rows across three arm families, 360 crank targets, four 601-sample requested trajectories, the chart and [screen.json](screen.json). Front, side and elbow commands are shared by the mirrored arms. CSV angles are in degrees, lengths in mm. The 21-axis photo reconstruction checks the crank independently. No trajectory here is an achieved path or a command file for hardware. No change to the seeded ranking is needed to rerun it.

For optional source checks, supply the [Robot Watch recording](https://robot.watch.impress.co.jp/video/rbw/docs/304/342/hina.wmv) or the [Microban URDF](https://github.com/Rhoban/microban/blob/main/src/model/urdf/robot.urdf) locally. Run `python research/full-body/offering/evidence.py stage path/to/hina.wmv` with FFmpeg to regenerate stage.csv in your current directory, or substitute `microban path/to/robot.urdf` to inspect the model. Both check the studied file identity first. No third-party footage, CAD, model weights or source code is bundled.
