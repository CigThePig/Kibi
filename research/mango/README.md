# Mango and Kibi's shoulder

[Project](../../README.md) · [Kibi calibration](../shoulder/calibration.md) · [Probe](probe.py) · [Raw results](results.json)

**Use Mango as a second check for a fixed head and a moving arm.** Retain Kibi's own geometry and calibration for design decisions. On 22 December 2026 we tested the [motion engine](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/.agents/skills/mango/scripts/simulate.py) and [plan resolver](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/.agents/skills/mango/scripts/plan.py) from `keivalya/mango` at `46da2b5`. We did not run the desktop application, an AI design session, firmware or hardware.

## What we ran

The arm is a 70 mm cylinder with stressed radius 7.5 mm. The mount is a placeholder, and the fixed head is an explicit box obstacle. The frame is shifted up 80 mm to keep the downward arm above ground. The four one-second strokes have independent signed rotation targets and command counts. Each row uses the same dimensional shifts as the [Kibi sweep](../shoulder/). A 1 mm gap is the trial minimum.

| Raise | 22 mm edge | 23 mm edge |
| ---: | ---: | ---: |
| 120° | 1.187 mm | 2.053 mm |
| 121° | 0.715 mm | 1.572 mm |
| 122° | 0.241 mm | 1.089 mm |
| 123° | 0.000 mm | 0.603 mm |

All eight minimum distances agreed with Kibi's nonnegative distance to within 0.00001 mm. For each failed gap check we compared the first threshold crossing with the analytic angle at constant speed, within 0.2 ms. Mango reports zero for overlap. Kibi's signed projection distinguishes penetration from first touch. The solvers share geometric assumptions and Open CASCADE underlies both CAD libraries. Keep the trigonometric check independent.

Two injected faults tested the checks themselves.

- **Wrong direction.** Reversing the actuator direction while keeping the positive 120° goal failed the rotation check.
- **Collision between samples.** We replaced the head with a small box on the path at 90°. The trace contains only the clear start and end poses. Mango refined the interval, reported a gap below 1 mm at about 0.653 s and found zero separation during the stroke.

The `fail` entries in [results.json](results.json) are expected detections. The probe exits unsuccessfully if a comparison or either fault detection breaks.

## What to borrow

| Upstream evidence | Kibi decision |
| --- | --- |
| [Benchmark and repair history](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/benchmarks/README.md) | An early reversed command reached review because the specification lacked a signed target. Freeze goals before generating a design, deliberately reverse the actuator in tests, and keep fault trials separate from unseen evaluations. |
| [Design contract](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/src/mango/contract.md) | Keep a part ID, physical envelope, joint frame and test for each requirement. Preserve unresolved bench checks when exporting. The default tool path uses ground-plane XY. A vertical wave needs XZ or a full 3D trace. |
| [Workflow and evidence](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/docs/ARCHITECTURE.md) | Tie saved outputs to the exact input files. Rebuild stale records after a dimension change. A cloud job could eventually provide the same inspection and comparison views for phone review. |
| [Motion solver](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/.agents/skills/mango/scripts/simulate.py) | The solver explicitly leaves moving self-contact unresolved. It can check an arm against a fixed obstacle. A turning head, moving ear or cable still needs paired moving geometry. The ideal rotation assumes no backlash or flex. |
| [Controller study](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/src/mango/plant.py) | Reuse the idea of injecting feedback faults. The wheel and ground model does not predict shoulder torque, heat or tracking under gravity. |

## Reproduce separately

Use a trusted checkout of the pinned Mango revision and a separate environment. Mango pins build123d 0.11.1. The Kibi CadQuery environment used a different OCP version. These commands run from Kibi's root on Linux with Python 3.12.

```sh
git clone https://github.com/keivalya/mango.git ../mango
git -C ../mango checkout --detach 46da2b5dad82918612321c8335a8a0e42a31316b
python3.12 -m venv ../mango/.venv
../mango/.venv/bin/python -m pip install build123d==0.11.1 cadquery-ocp-novtk==7.9.3.1.1
../mango/.venv/bin/python research/mango/probe.py ../mango
```

The probe checks both external script digests before import. Our test used those two files with Python 3.12.16, build123d 0.11.1 and cadquery-ocp-novtk 7.9.3.1.1. A repeat produced identical JSON. The regular Kibi workflow has no Mango dependency.

Mango is by Keivalya Pandya. See [Apache 2.0](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/LICENSE) and the [upstream notice](https://github.com/keivalya/mango/blob/46da2b5dad82918612321c8335a8a0e42a31316b/NOTICE). This directory contains the Kibi experiment and its results. Upstream code stays in the separate checkout.
