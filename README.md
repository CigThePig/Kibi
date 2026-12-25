# Kibi

Kibi is a small expressive humanoid, about **35 cm** tall, with a big head, a black bob and a red bow. The first two jobs are greeting someone and offering them a cup.

![Five possible Kibis at 35 cm, from a bust on a stand to twelve-servo legs](design/configurations.svg)

**Where things stand.** Nothing has been built or measured. Every number is an estimate or a simulation, and the design is still open: height, proportions, legs, and whether the joints use bought servos or drives of our own.

**What comes next.** Pick a look from the [cut-out sheets](design/looks-to-print.pdf), measure the first servos, and draw the head and arms on a stand. The [plan](design/plan.md) has the steps and says what settles each open choice.

## Try an idea

Every version of Kibi is a few lines in [configs.json](design/configs.json): height, look, arm length, feet, legs and drives. One command takes an idea through sizing, a simple 3D model and simulated greetings, and compares it with others.

**From a phone.** Open [Try an idea](https://github.com/CigThePig/Kibi/actions/workflows/try.yml), tap *Run workflow* and type something like `linked; linked height_mm=325 look=slim`. The comparison appears in the run's summary. The download holds a page where you can turn each Kibi around and play its trials.

**On a computer.**

```sh
python engine/sizing/size.py linked --try look=slim        # seconds, needs only Python 3.11
pip install -r engine/requirements.txt                     # for everything below, Python 3.12
python engine/workbench.py linked "linked look=slim"       # about a minute for each Kibi
python engine/tests.py                                     # after changing the engine
```

Each answer keeps three things apart: what was **shown to fail**, what is **in doubt** because it hangs on a guess, and what **nobody has checked**. Not failing is never proof that a design works.

## What is here

| | |
| --- | --- |
| **[design/](design/)** | The Kibi we are working on. The [plan](design/plan.md), the [configurations](design/configs.json), the [drives](design/parts.json) and [what Kibi has to do](design/trials.json) |
| **[engine/](engine/)** | The tools for any Kibi: sizing, CAD, physics, clearances, scoring, calibration and their tests |
| **[reference/](reference/)** | What we learned. [Inspiration](reference/inspiration.md), [lessons](reference/lessons.md) and the [25 cm Kibi](reference/kibi-25cm/), kept as a benchmark |
