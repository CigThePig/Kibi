# How much extra rotation can a wave tolerate?

[Project](../../README.md) · [Calibration and wave replay](calibration.md) · [Mango comparison](../mango/) · [RoboParty research](../roboparty/) · [All 99 designs](gaps.csv)

Kibi's 120° side raise can lose the trial 1 mm gap before the arm actually touches the head. With the assumed dimensional shifts, raising the underside of the head by 1 mm increases the extra rotation available at that gap from **0.40° to 2.18°**. Keep the 22 mm edge as a comparison and try the 23 mm edge in the next assembly. Both use an 18 mm overhang. Neither is a manufacturing specification.

![Gap versus extra raise for the two head edges. The 22 mm edge crosses 1 mm at 0.40° extra and the 23 mm edge at 2.18°.](clearance.svg)

| Actual raise | 22 mm edge | 23 mm edge | Designs with at least 1 mm gap |
| ---: | ---: | ---: | ---: |
| 120° | 1.187 mm | 2.053 mm | 44 / 99 |
| 121° | 0.715 mm | 1.572 mm | 40 / 99 |
| 122° | 0.241 mm | 1.089 mm | 34 / 99 |
| 123° | −0.236 mm | 0.603 mm | 30 / 99 |

The dots mark the **1 mm threshold**. First contact occurs later, at 122.505° and 124.233° respectively. The original [phone diagram](../workflow/Kibi-Reach.html) draws nominal dimensions and reports its variation check at 120° only. Its first-contact angles therefore differ from these stressed cases.

## Reproduce

From the repository root with Python 3.10 or later, the first two commands use the standard library. The last command also needs CadQuery (tested with 2.7.0).

```sh
python research/shoulder/sweep.py
python -m unittest discover -s research/shoulder -v
python research/shoulder/sweep.py --cad
```

To save the grid, add `--csv new-grid.csv` with an unused filename. To rebuild the plot run `python research/shoulder/chart.py > research/shoulder/clearance.svg` in a UTF-8 shell. The tests compare both published files against freshly computed outputs.

## Model and checks

[The original record](../workflow/proposed-record.json) supplies the reference dimensions, offsets, target and trial minimum. The grid spans edge heights 15–25 mm and overhangs 12–20 mm in 1 mm steps. For a trial pair (H, D), lower the head edge to h = H − 1 mm, increase overhang to d = D + 1 mm and increase arm radius from 7 to 7.5 mm. These shifts give the smallest gap in this range. The tests also enumerate all eight extreme combinations.

For angle θ measured outward from arm down, the signed corner projection in millimetres is

```text
gap = h sin(θ) + d cos(θ) − 7.5
```

The projection along the arm lies within its 70 mm span. The gap decreases continuously from 120° to 123°, so the upper end of each angular interval gives its worst gap. The solver finds the 1 mm and zero crossings analytically. A negative projection indicates overlap. Its magnitude need not describe a general 3D penetration depth.

**Checked on 22 December 2026.** The 120° slice reproduced all 99 [archived distances](../workflow/out/search.csv). CadQuery 2.7.0 compared the 96 × 64 × 80 mm head box and finite arm cylinder at all 396 poses. Every solid distance agreed with the positive part of the projection within 0.000001 mm. Boolean intersection confirmed positive volume in all 205 predicted overlaps. Regression tests include a deliberately lowered 17 mm edge and check both sides of each crossing.

**Still unknown.** The extra 0–3° is a sensitivity study. No drive has been measured. Zero offset, play on reversal and transient overshoot can occur together. Measure the peak actual angle under load in both directions. Use that measured range for a future sweep with the head turning, shoulder cover, ears, wiring and flex included. The precision of the calculations says nothing about the accuracy of a manufactured joint.
