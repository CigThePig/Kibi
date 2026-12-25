# Inspiration, and what Kibi takes from it

**Hina gives the acting, Microban a body that works at this size, and ONMIKRO the case for building our own joints.** The others give ways of testing. Everything here is a reference. No outside code, drawings or footage are in this repository.

| Source | What Kibi takes | What stays out |
| --- | --- | --- |
| **Hina**, by Mujaki, 2009. 36 cm, 1.1 kg, 21 joints. [Build notes](https://web.archive.org/web/20090627013209/http://clockwork.shikisokuzekuu.net:80/HINA.html), [diary](https://web.archive.org/web/20090621222315/http://mujaki.blog.shinobi.jp/), [stage report](https://robot.watch.impress.co.jp/docs/news/304342.html) | The size, the slim look and calm staged scenes. Sprung pigtails that keep moving after the head stops, which Kibi's bow can copy | A 150 g head, which its maker blamed for wobble. Servo boards cut down to fit, which its maker suspected of overheating |
| **[Microban](https://github.com/Rhoban/microban)**, by Rhoban. About 30 cm, 819 g, 19 XL330 servos. [Simulator](https://github.com/Rhoban/microban_sim) | Three joints per arm. Proof that small servos can walk at this size. Measuring servos before simulating them | Files and code. Hardware is CC BY-NC-SA 4.0 and software GPLv3 |
| **[ONMIKRO](https://onmikro.com/)**, by Oleksandr Stepanenko. [Video](https://www.youtube.com/watch?v=HN_9YfSDf6k), [article](https://motionlayer.company/en-us/blogs/news/oleksandr-stepanenkos-precision-robotics) | One small body per joint that holds the motor, the reducer, the encoder and its controller. See [our own joint drives](#our-own-joint-drives) | Micrometre precision, which a cup doesn't need. The site states no sizes, loads or prices |
| **[BAM](https://github.com/Rhoban/bam)**, by Rhoban | A way to measure a servo's friction and play. Its [list](https://bam.readthedocs.io/en/latest/usage/actuators.html) has the STS3215 at 7.4 V and the XL330 | |
| **[MiniLoong and RL-Boy](https://github.com/loongOpen/MiniLoong)**. 80 cm | Arms and legs controlled separately, so a gesture doesn't care which legs are below | Its motors and size |
| **RoboParty** [hardware](https://github.com/Roboparty/rpo_hardware) and [test rig](https://github.com/Roboparty/RP1_test) | Pins that set each joint to zero. A check that each command moves the right joint the right way. Calibrating on one motion and testing on another. Holding out a whole remounted arm, not just more frames of the same one | Large motors. [RoboRAS](https://github.com/Roboparty/RoboRAS) is for non-commercial research only |
| **[Human-Humanoid Tools](https://github.com/Roboparty/human-humanoid-tools)** | A way to copy human motion onto Kibi, once a body exists. If the arms then stay spread, look at its shoulder setting before blaming the mechanics | Not needed yet |
| **[Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini)**. About 42 cm on two legs | The first place to look if Kibi should learn to walk | A bird's body |
| **[Mango](https://github.com/keivalya/mango)** | Goals written down before a design is made, and tests with a reversed motor. The [head-turn study](kibi-25cm/#the-other-studies) can use two of its files as a second opinion | The tool. It only checks one arm against a fixed head |
| **[Backlash in UART servos](https://zenodo.org/records/19261714)** | The lever and gauge method for the [servo test](../design/plan.md#2-measure-the-drives) | |

Tools that worked well are [CadQuery](https://github.com/CadQuery/cadquery) for CAD and [MuJoCo](https://github.com/google-deepmind/mujoco) for physics. Both are Apache 2.0. Use [KiCad](https://www.kicad.org/) if Kibi ever needs its own board.

## Our own joint drives

Bought servos are the quick way to a first Kibi. A drive of our own is a second way that stays open, because a servo's shape decides much of the body around it. The arms are the best place for one: their loads are small, they are what people watch, and free play shows there first.

**What ONMIKRO shows.** The Montreal company makes ["subminiature precision robotics"](https://onmikro.com/about). Motionlayer describes a three-joint arm by Stepanenko whose [drives](https://motionlayer.company/en-us/blogs/news/oleksandr-stepanenkos-precision-robotics) "use brushless motors, Tinymovr R3 motor controllers, and strain-wave reducers" and can be moved by hand. A [later post](https://www.linkedin.com/posts/wevolver_miniature-3-axis-robotic-arm-in-this-video-activity-7103066559803232256-PPdD) adds absolute encoders and controllers inside the arm. So all four parts fit in one small joint. These sources give no measured size, mass or torque of a drive.

**What could go into one of ours.**

| Part | Example | Known | Open |
| --- | --- | --- | --- |
| Reducer | [Harmonic Drive CSF mini, size 5](https://www.electromate.com/media/assets/catalog-library/pdfs/harmonic-drive/harmonic_csf_mini_catalog.pdf) | 25 g as a gearhead, 29 mm across, 600 mN·m rated at 100:1, 3 arc minutes of play and flex. Kibi's shoulder needs 40 to 60 mN·m | Price. No shop price found |
| Motor | Brushless, 3 to 5 W, which the catalogue names for this size | | Which one, its size and its heat in a closed arm |
| Controller | [Tinymovr M5](https://tinymovr.readthedocs.io/en/latest/hardware/overview.html), up to 5 A, with a magnetic encoder on the board | Meant for gimbal motors and light joints | Size, and whether it shares a bus with bought servos |
| Cheaper reducer | A printed planetary or cycloidal gear | Hobby builds exist | None we found states mass and play at under 100 g |

**What the tools say so far.** `STRAIN5` in [parts.json](../design/parts.json) is an invented drive around that real gear: 29 × 29 × 42 mm and 50 g, much of it guessed. These are three versions of the bust in simulation:

| Drives in the arms | Hand wobble | Hard cases | Added mass | Servos alone |
| --- | ---: | ---: | ---: | ---: |
| STS3032 shoulders, SC09 elbows | 1.4 mm | 29 of 36 | | CA$313 |
| STS3032 everywhere | 0.9 mm | 32 of 36 | 15 g | CA$403 |
| STRAIN5 everywhere | 0.7 mm | 33 of 36 | 191 g | unknown |

A stronger bought elbow already brings most of the gain. So our own drive has to win on size, weight or looks, and at 42 mm the elbow would be twice as wide as the arm. It would have to get much smaller and lighter first.

**How to try another idea.** `python engine/sizing/size.py linked --needs` prints what every joint asks of its drive: angle, load, size and mass to beat. Add the idea to `parts.json` with its guesses marked, and the whole workbench can use it.

An older idea, a motor nested inside a larger one, is still [ruled out](lessons.md#dropped) for the shoulder.

## Proportions

Shares of the height from soles to crown. Hina's come from one photo, so treat them as estimates.

| | 25 cm Kibi | Hina | Middle |
| --- | ---: | ---: | ---: |
| Head | 32% | 26% | 29% |
| Shoulders above the floor | 58% | 71% | 64.5% |
| Hips above the floor | 28.5% | 48% | 38.5% |
| Arm, shoulder to palm | 28% | 32.5% | 31% |
| Distance between shoulders | 24% | 24.5% | 24.5% |

## Why Hina's coffee scene works

Hina grinds coffee, slumps, carries on and hands the cup to a person. It is always clear what Hina is paying attention to.

- **Turn the face first, then move the hands.** Hold still long enough for the face to be read.
- **Show effort with the whole body.** A wide stance, one free arm and a pause after hard work.
- **End by waiting.** The cup is held out until the person reacts.
- **Staging is fine if we say so.** The crank was tied to Hina's hand and the kettle was empty. Filming took about three weeks. Kibi's videos should state every attachment and every helping hand.

## The six-second offer

This is Kibi's own timing. The cup is fixed to the hands or cradle throughout.

| Time | Kibi |
| --- | --- |
| 0 to 1 s | Holds the cup close. The head starts to turn 18° toward the person at 0.75 s |
| 1 to 2.5 s | Holds the cup out, from 55 to 90 mm in front of the shoulders and 35 mm below them |
| 2.5 to 4.5 s | Waits. The bow comes to rest |
| 4.5 to 6 s | Draws the cup back and looks ahead again |

Then try one change at a time, such as moving everything at once, or drawing back a little and offering again.
