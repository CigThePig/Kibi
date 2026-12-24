# Inspiration, and what Kibi takes from it

**Hina gives the acting, Microban the body, and the rest give ways of testing.** Everything here is a reference. No outside code, drawings or footage are in this repository.

| Source | What Kibi takes | What stays out |
| --- | --- | --- |
| **Hina**, by Mujaki, 2009. 36 cm, 1.1 kg, 21 joints. [Build notes](https://web.archive.org/web/20090627013209/http://clockwork.shikisokuzekuu.net:80/HINA.html), [diary](https://web.archive.org/web/20090621222315/http://mujaki.blog.shinobi.jp/), [stage report](https://robot.watch.impress.co.jp/docs/news/304342.html) | The size, the slim look and calm staged scenes. Sprung pigtails that keep moving after the head stops, which Kibi's bow can copy | A 150 g head, which its maker blamed for wobble. Servo boards cut down to fit, which its maker suspected of overheating |
| **[Microban](https://github.com/Rhoban/microban)**, by Rhoban. About 30 cm, 819 g, 19 XL330 servos. [Simulator](https://github.com/Rhoban/microban_sim) | Three joints per arm. Proof that small servos can walk at this size. Measuring servos before simulating them | Files and code. Hardware is CC BY-NC-SA 4.0 and software GPLv3 |
| **[BAM](https://github.com/Rhoban/bam)**, by Rhoban | Measured models of small servos, including the STS3215 | |
| **[MiniLoong and RL-Boy](https://github.com/loongOpen/MiniLoong)**. 80 cm | Arms and legs controlled separately, so a gesture doesn't care which legs are below | Its motors and size |
| **RoboParty** [hardware](https://github.com/Roboparty/rpo_hardware) and [test rig](https://github.com/Roboparty/RP1_test) | Pins that set each joint to zero. A check that each command moves the right joint the right way. Calibrating on one motion and testing on another | Large motors. [RoboRAS](https://github.com/Roboparty/RoboRAS) is for non-commercial research only |
| **[Human-Humanoid Tools](https://github.com/Roboparty/human-humanoid-tools)** | A way to copy human motion onto Kibi, once a body exists | Not needed yet |
| **[Open Duck Mini](https://github.com/apirrone/Open_Duck_Mini)**. About 42 cm on two legs | The first place to look if Kibi should learn to walk | A bird's body |
| **[Mango](https://github.com/keivalya/mango)** | Goals written down before a design is made, and tests with a reversed motor | The tool. It only checks one arm against a fixed head |
| **[Backlash in UART servos](https://zenodo.org/records/19261714)** | The lever and gauge method for the servo test in step 2 | |

Tools that worked well are [CadQuery](https://github.com/CadQuery/cadquery) for CAD and [MuJoCo](https://github.com/google-deepmind/mujoco) for physics. Both are Apache 2.0. Use [KiCad](https://www.kicad.org/) if Kibi ever needs its own board.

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
