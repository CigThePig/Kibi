# Kibi

Kibi is a research project for an expressive humanoid robot about **25 cm tall**. The first goal is to make a design change from a phone, run the engineering checks in the cloud and see exactly where a proposed mechanism works or fails.

[Read the 20-page report](research/workflow/Kibi-Workflow.pdf) · [Watch the 15-second comparison](research/workflow/out/Kibi-Reach.mp4) · [Replay the experiments](research/workflow/README.md)

## Can Kibi turn and wave at the same time?

[Open the two-joint study](research/wave/) · [Run a comparison on GitHub](https://github.com/CigThePig/Kibi/actions/workflows/wave.yml)

With a **25 mm head edge**, turning 26° at the peak of our synthetic wave produces **0.69 mm of overlap**. Delaying the same turn by 270 ms gives **2.33 mm of clearance**. The model keeps at least 1.31 mm across a 100 ms timing window. The trial target is 1 mm. Neither angle nor clearance has been measured on hardware.

The workflow connects Mango joint replay, Kibi’s calibration and moving-part checks, MuJoCo distance comparisons and CadQuery STEP exports. The run artifact includes a self-contained **Kibi-Wave.html** for rotating the model and replaying the first interference on a phone.

## Can Kibi’s arm clear the head during a wave?

The first study raises a straight 70 mm arm to 120° from vertical down. A box reserves space for the head. The red dot marks the corner that limits movement. The dashed outline shows the angle of first contact.

<p align="center">
  <img src="research/workflow/out/base.png" width="31%" alt="Baseline with 4.01 mm overlap">
  <img src="research/workflow/out/lift.png" width="31%" alt="Higher edge with 0.32 mm nominal clearance">
  <img src="research/workflow/out/fit.png" width="31%" alt="Reshaped head with 3.05 mm nominal clearance">
</p>

| Head edge above pivot / overhang | Nominal gap | Gap with assumed variation |
| --- | ---: | ---: |
| 15 / 20 mm | −4.01 mm | −5.88 mm |
| 20 / 20 mm | +0.32 mm | −1.55 mm |
| 22 / 18 mm | +3.05 mm | +1.19 mm |

A negative gap means interference. The variation test lowers the edge by 1 mm, adds 1 mm of overhang and increases the arm radius by 0.5 mm. Of the [99 combinations](research/workflow/out/search.csv), 44 kept at least 1 mm of clearance under those assumptions. These are trial dimensions. The final shape and actuators are open questions.

**Try it on a phone.** Download [Kibi-Reach.html](research/workflow/Kibi-Reach.html?raw=1) and open it in a browser. It works offline. The sliders calculate geometry and gravity loads. The video above shows all three presets if the phone blocks local scripts.

### What if the arm goes a little too far?

At 122°, the 22 / 18 mm shape leaves **0.24 mm** under the same dimensional variation. Raising the underside of the head by 1 mm leaves **1.09 mm**. The dots below mark where each design crosses the trial 1 mm gap. Extra rotation is hypothetical until we measure a joint.

![Shoulder clearance as the arm rises past 120 degrees](research/shoulder/clearance.svg)

[See the 396 CAD checks and replay instructions](research/shoulder/) · [Explore the RoboParty research and proposed bench test](research/roboparty/)

Run the calculation and regression tests from the repository root with Python 3.10+ and no extra packages.

```sh
python research/shoulder/sweep.py
python -m unittest discover -s research/shoulder -v
```

### Could the simulation miss a collision?

A [one-axis calibration test](research/shoulder/calibration.md) fits delay, response and direction-dependent error on one motion, then predicts a different wave. A brief synthetic disturbance at 0.44 s pushes the arm into the 22 mm head envelope even though the prediction leaves a gap. The test checks that the discrepancy is visible.

We also [ran Mango’s motion engine](research/mango/) on eight shoulder strokes. It agreed with the fixed-head calculations and detected a reversed drive and an obstacle between samples. The [combined replay](research/wave/) adds the moving head and a shoulder cover.

## What the experiments found

| Question | Finding | Evidence |
| --- | --- | --- |
| Can a motor fit inside a larger motor? | The bare perpendicular envelopes leave 1.38 mm at the closest corner. A straight link still crosses the outer ring. | [STEP geometry](research/workflow/out/bare_envelopes.step) · [CAD check](research/workflow/ring.py) |
| Can simulation detect a collision inside a hollow part? | One 64-piece approximation passed 1,980 sampled poses, then missed a 0.01 mm overlap between samples. | [Contact results](research/workflow/out/ring_result.json) |
| How much torque does a gesture need? | For a 50 g arm holding 20 g horizontally, the ideal static moment is 30.9 mN·m. The formula and simulation agreed across 10,323 cases. | [Load study](research/workflow/out/arm_result.json) |
| Would a board check catch crossed traces? | The crossing was missed in the loose-trace fixture and detected with labelled pads. | [Loose traces](research/workflow/out/bare/drc_summary.json) · [Anchored traces](research/workflow/out/drc_summary.json) |
| Can we check power and heat calculations? | A simple circuit and a heat conduction model matched independent calculations. | [Supply transient](research/workflow/out/supply.json) · [Mesh convergence](research/workflow/out/thermal.json) |

## Where development starts

The [workflow study](research/workflow/) contains the scripts, saved runs, [45 references](research/workflow/sources.json) and a [proposed data record](research/workflow/proposed-record.json). The [shoulder study](research/shoulder/) now reads that record and checks its 120° results against the original experiment. The other studies still have separate inputs.

1. Try a fresh motion against the 25 mm candidate, including head tracking error, ear pieces and a cable envelope.
2. Compare reshaping the underside and retiming the turn while preserving the gesture.
3. Compare a torso-mounted drive and short fork with a geared shoulder. Keep the nested motor concept in the comparison if a supported arm link can clear the ring.
4. Check passive fit and add a repeatable zero reference. Reserve one wave for a [blind comparison against the simulation](research/roboparty/#one-shoulder-experiment).

**Hardware status** — No physical robot or working joint has been validated. The geometry, circuit fixtures and motion examples are for research only.
