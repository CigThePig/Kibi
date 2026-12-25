# The 25 cm Kibi, a benchmark

These are the inputs and published results of the first Kibi studies, from December 2026. They stay as they were, so that any later version of the [engine](../../engine/) can be tested against a known answer. They say nothing about which 35 cm Kibi is best. New designs live in [design](../../design/).

It was all simulation. Nothing was built, bought or measured.

## Run it again

```sh
python engine/benchmark.py                        # the short form of all studies, about 4 minutes
python engine/benchmark.py whole-body challenge   # every pair of legs on the 40 random cases, 5 minutes
python engine/benchmark.py whole-body full        # everything, about 25 minutes
```

This first checks that the published files are untouched. It then repeats the trials and compares every verdict and number with the published ones. Numbers may differ by 2%.

**Three of the 288 trials in the full whole-body study hang on rounding.** Another processor, or a mass that differs by a few parts in a billion, moves them. In one of them, *worst lively* for the two legs with STS3032 servos, that decides between pass and fail. The benchmark runs such a trial again with tiny changes and lists it as too close to call. The recommended legs win either way.

## The whole-body study

Which legs should a 250 mm Kibi get for a greeting?

| | Two servos, SC09 | Two servos, STS3032 | Ten servos, SC09 | Ten servos, STS3032 |
| --- | ---: | ---: | ---: | ---: |
| Verdict | **chosen** | feasible | feasible | out |
| Mass | 334 g | 350 g | 473 g | 552 g |
| Whole robot, shipped and taxed | CA$906 | CA$1,012 | CA$1,036 | CA$1,563 |
| Required trials | 26 of 26 | 26 of 26 | 26 of 26 | 21 of 26 |
| Hard cases | 17 of 20 | 17 of 20 | 16 of 20 | 0 of 20 |
| Fresh random cases | 31 of 40 | 34 of 40 | 8 of 40 | 0 of 40 |

The three feasible ones counted as equal in the hard cases, so price decided. The [full summary](whole-body/results/summary.md) has two mixed versions as well, and every failure.

## The other studies

| Study | Answer | Files |
| --- | --- | --- |
| **Shoulder.** Servo at the joint (B2) or gears from the torso (A2)? | B2. A2 never came to rest in time after a wave | [Summary](shoulder/results/summary.md) |
| **Head turn.** Can Kibi turn its head while an arm is up? | Yes, with the lower side edges of the head cut back by 4 mm | [Summary](head-turn/results/summary.md) |
| **Calibration.** Does a servo model fitted on one motion predict another? | On average, but a short knock in the test data still went unseen until the errors were looked at one by one | [Data](calibration/) |
| **Cup.** What would it take to offer one? | Elbows, arms of about 110 mm and a height of 325 to 350 mm | [Numbers](whole-body/offer/screen.json) |

The two measurement plans, for the [shoulder](shoulder/measurements/) and the [unpowered legs](whole-body/measurements/), were never carried out. Their methods carry over to the next body.

## What is frozen

- **Inputs.** The `experiment.json`, `design.json` and `candidates.json` files fixed the trials, limits and dimensions before the last cases were drawn. `frozen.json` holds their checksums, and the random cases follow from its own checksum. The simulator refuses to run the study if one of them changes.
- **Checksums.** The `SHA256SUMS` files here and in the result folders cover every input and published result. The tests and the benchmark check them first.
- **Code.** The engine may change. Each new record lists the files that differ from the frozen ones. The code exactly as it was, with the videos and print files, is in the history at [commit 094c014](https://github.com/CigThePig/Kibi/tree/094c014c5f5c309552e3fc4f8d3e0f34a85c0dbb/research).

Print files and CAD can be made again with `python engine/whole-body/exports.py runs/workshop L2-SC09`.
