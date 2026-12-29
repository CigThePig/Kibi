# Kibi

Kibi is a small expressive humanoid, about **35 cm** tall, with a big head, a black bob and a red bow. The first two jobs are greeting someone and offering them a cup.

![Five possible Kibis at 35 cm, from a bust on a stand to twelve-servo legs](design/configurations.svg)

**The character is drawn.** The Kibi from the [concept art](design/concept.jpg) now exists as real parts: 17 servos, a printed frame and printed shells that come off one by one. `python engine/character.py build` writes a 3D page, print files, a STEP file and simulator files. The [guide](engine/character/) shows how to leave parts out, swap servos and add your own.

![The drawn Kibi, the same with see-through shells, and pulled apart](design/character.png)

**Kibi can have hands that move.** One small servo in each opens the fingers or points, and springs close them. So far that is a drawing and a simulation, and the mitten stays until a real hand has been held. [How they compare, and what to print first](design/hands/).

![Kibi with mittens, waving with an open hand, pointing, and ready for a cup](design/hands/pictures/kibi.png)

**Kibi can have a wrist.** A second arm is drawn with two printed gears in shoulder and elbow and a hand that turns by itself, so Kibi can offer an open palm. It is slimmer and hangs closer, but its shoulder motor has less to spare. It is a drawing and a simulation too, and the first arm stays the default. [How it works, what fails, and what to print first](design/arms/).

![The old arm and the new one, and what the new one can do](design/arms/pictures/scenes.png)

**Kibi can have hips.** A second pair of legs is drawn with the servos beside the joints, pulling on them with cranks and rods. It is slimmer at hip and knee, stands on one foot without straining a servo, and falls less often in the hard cases. Again only a drawing and a simulation, and the first legs stay the default. [How they work, what fails, and what to try first](design/legs/).

![Down and up, a bow, the weight on one foot, one foot in the air, and one small step](design/legs/pictures/moves.png)

**Where things stand.** Nothing has been built or measured. Every number is an estimate or a simulation, and the design is still open: height, proportions, legs, and whether the joints use bought servos or drives of our own.

**What comes next.** Measure the first servo, print one elbow around it, and then build the head and arms on a stand. The [plan](design/plan.md) has the steps and says what settles each open choice.

## Show it to somebody

`python engine/character/demo.py` makes one page for guests: `runs/demo/Kibi.html`. Kibi says hello, offers a cup, points, bows, stands on one foot, takes a step and catches a push, one by one or as a show that runs by itself. Then it comes apart. The page works on a phone and offline, and every move in it comes from the project's own simulations.

## Try an idea

Every version of Kibi is a few lines in [configs.json](design/configs.json): height, look, arm length, feet, legs and drives. One command takes an idea through sizing, a simple 3D model and simulated greetings, and compares it with others.

**From a phone.** Open [Try an idea](https://github.com/CigThePig/Kibi/actions/workflows/try.yml), tap *Run workflow* and type something like `linked; linked height_mm=325 look=slim`. The comparison appears in the run's summary. The download holds a page where you can turn each Kibi around and play its trials. Type `character without=bow` or any other change to the drawn body, `expressive` for the one with moving hands, `articulate` for the one that also turns its wrists or `poised` for that one on the new legs, and it also holds the 3D page and the print files.

**On a computer.**

```sh
python engine/sizing/size.py linked --try look=slim        # seconds, needs only Python 3.11
pip install -r engine/requirements.txt                     # for everything below, Python 3.12
python engine/workbench.py linked "linked look=slim"       # about a minute for each Kibi
python engine/character.py build                               # the drawn character, with print files
python engine/character/demo.py                            # the page for guests, a few minutes the first time
python engine/tests.py                                     # after changing the engine
```

Each answer keeps three things apart: what was **shown to fail**, what is **in doubt** because it hangs on a guess, and what **nobody has checked**. Not failing is never proof that a design works.

## What is here

| | |
| --- | --- |
| **[design/](design/)** | The Kibi we are working on. The [plan](design/plan.md), the [configurations](design/configs.json), the [drives](design/parts.json), the [hands](design/hands/), the [arms](design/arms/), the [legs](design/legs/) and [what Kibi has to do](design/trials.json) |
| **[engine/](engine/)** | The tools for any Kibi: sizing, CAD, physics, clearances, scoring, calibration and their tests |
| **[reference/](reference/)** | What we learned. [Inspiration](reference/inspiration.md), [lessons](reference/lessons.md) and the [25 cm Kibi](reference/kibi-25cm/), kept as a benchmark |
