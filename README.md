# Kibi

Kibi is a small expressive humanoid, about **35 cm** tall, with a big head, a black bob and a red bow. The first two jobs are greeting someone and offering them a cup.

![Five possible Kibis at 35 cm, from a bust on a stand to twelve-servo legs](docs/configurations.svg)

**What comes next.** Build one test body with a head, arms and legs that can be swapped. Start with the head and arms on a stand, and choose the legs later from tests. The [plan](docs/plan.md) has the steps and says what settles each open choice.

**First thing to do.** Print the [cut-out sheets](docs/looks-to-print.pdf), stand the three looks next to each other and pick one.

**Where things stand.** Nothing has been built or measured. All numbers are estimates.

## Try an idea

Every version of Kibi is a few lines in [configs.json](sizing/configs.json): height, look, arm length, feet, legs and servos. The sizing tool checks each one in a second for weak servos, short arms, tipping, parts that don't fit and price. It cannot show that an idea works, only that it fails.

**From a phone.** Open [Try a configuration](https://github.com/CigThePig/Kibi/actions/workflows/sizing.yml) and tap *Run workflow*. Type a configuration such as `linked` and a change such as `height_mm=325 look=slim`. The answer appears in the run's summary, next to the original.

**On a computer.** Python 3.11 or later is enough, with nothing to install.

```sh
python sizing/size.py                                      # every configuration
python sizing/size.py linked --try look=slim --try servos.squat=SC09
python sizing/size.py ten --draw kibi.svg                  # with a picture to scale
python -m unittest discover -s sizing                      # tests
```

To keep an idea, add it under `configs` in configs.json with one line on why.

## What is here

| | |
| --- | --- |
| [docs/plan.md](docs/plan.md) | The direction, what is open, and the steps to a final design |
| [docs/lessons.md](docs/lessons.md) | What the 25 cm studies taught us, and what has to be done again |
| [docs/inspiration.md](docs/inspiration.md) | Hina, Microban and the others, and what Kibi takes from each |
| [sizing/](sizing/) | Configurations, servo data, the sizing tool and its tests |

The 25 cm studies, with their CAD, simulator, videos and print files, are in the history at [commit 094c014](https://github.com/CigThePig/Kibi/tree/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb).
