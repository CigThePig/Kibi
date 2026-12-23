# What Kibi can learn from RoboParty

[Project](../../README.md) · [Shoulder clearance study](../shoulder/) · Research reviewed 22 December 2026

**Start with one question. Can the simulated shoulder predict where a real arm will stop during a wave?** RoboParty publishes a way to compare the two, test fixtures for repeated loading and tools for transferring motion between different bodies. For a 250 mm character, the immediate value is in how they measure errors and reproduce movements. Keep Kibi's small joint design and its own mechanical checks.

## What changes first

| Decision | Evidence and application |
| --- | --- |
| Include angular error in the reach test | The [new sweep](../shoulder/) shows that a 22 mm head edge with 18 mm overhang has only 0.40° of extra travel before the assumed 1 mm clearance is lost. A 23 mm edge allows 2.18°. Compare both before settling on a silhouette. |
| Give the shoulder an observable zero | [Roboto Origin revisions](https://github.com/Roboparty/rpo_hardware/blob/e60f6745b27b2331dff28c01284c1fe6cee74d42/README.md) introduced pin calibration, reinforced structure, a waist limit and more integrated electronics. [RP1 zeroing](https://github.com/Roboparty/roboparty_deploy/blob/8e5b6fd7aa672b1e8b9b51183fa988ee1a9c0e7e/docs/rp1_deploy.md) uses different references for different joints. Try a removable alignment fixture or index marks and check repeatability after reassembly. |
| Check which joint each command reaches | [RP1 configuration](https://github.com/Roboparty/roboparty_deploy/blob/8e5b6fd7aa672b1e8b9b51183fa988ee1a9c0e7e/docs/configuration.md) separates motor order, direction and zero offsets. For Kibi, check the logical joint, physical channel, sign and degree/radian conversion with recorded data. Inject a swapped channel and a reversed direction to verify the checker. |
| Keep calibration and evaluation separate | [RoboRAS replay](https://github.com/Roboparty/RoboRAS/blob/e5a51c8e72a0383ee62a28a18066a26bfcd2ee75/piper/verify/README.md) initializes the simulation once and replays the same commands. Feeding measured positions back at each step could conceal tracking errors. Use a separate held-out gesture. |

## One shoulder experiment

The [offline estimator and synthetic replay](../shoulder/calibration.md) implement the one-axis prediction and scoring part of this plan. No Kibi hardware has been tested.

1. **Establish a reference.** Compare the torso drive and short fork with the offset servo using the same 70 mm arm, head reference and trial 20 g hand load. Check passive clearance and the cable route. Mark the stationary frame and moving output so an external camera can distinguish fixture drift from arm motion.
2. **Measure the measuring system.** Check scale and lens distortion against a known length in the motion plane. Measure repeatability at a stationary pose and after remounting. If uncertainty could hide a 1 mm gap or a 0.40° shift, report that comparison as unresolved.
3. **Fit one run.** Once a secured fixture and local motion limits exist, use slow reversals and holds to estimate zero offset, play, lag and load-dependent flex. Log requested angle, encoder reading, independent marker angle, time, load, voltage, current and temperature where available. Keep missing samples explicit.
4. **Predict an unseen wave.** Freeze the calibration, motion file, limits and predicted ranges. Initialize the simulation from the measured start pose. Replay identical timestamped commands in simulation and on the fixture. Reserve subsequent observations for scoring. Compare peak overshoot, minimum gap, return-to-zero error and timing. Preserve the first disagreement and its video frame. Keep the raw time alignment visible if estimating lag.
5. **Repeat and inspect.** Recheck the baseline after cycling and after reassembly. Compare noise, wear, warm drift, energy per wave and interrupted runs. Record interventions separately. Count a completed gesture and a passing engineering check separately.

The [RP1 fixture project](https://github.com/Roboparty/RP1_test/blob/3eacb00caf1fb48421064cd7e658685676c0e4fd/README.md) includes hardware files for arm, torso and leg rigs, recording software and a mock mode. Its [18 draft methods](https://github.com/Roboparty/RP1_test/blob/3eacb00caf1fb48421064cd7e658685676c0e4fd/test-cases/README.md) and [inspection sheet](https://github.com/Roboparty/RP1_test/blob/3eacb00caf1fb48421064cd7e658685676c0e4fd/test-cases/checklist.md) distinguish baseline measurements, accepted limits, missing evidence and retests. Borrow those distinctions. Choose loads, allowable errors and duty cycles from Kibi's eventual components. A small fixture and timestamped files should suffice for the first comparison.

## Simulation and calibration

[RoboRAS](https://github.com/Roboparty/RoboRAS/blob/e5a51c8e72a0383ee62a28a18066a26bfcd2ee75/README.md) treats sensor alignment, mechanism geometry and controller response as separate sources of error. A camera offset can bias an entire set of observations. Hundreds of frames from the same pose may tell us little about repeatability between assemblies. Hold out whole movements and, later, entire remounts. Vary simulated parameters using measured ranges once enough independent runs exist.

The [authors' preprint, sections 4.1–4.2](https://arxiv.org/abs/2612.12589) reports a reduction in closed-loop 3D flange error from 68.52 to 7.34 mm and 88% pick-and-place success in a Piper experiment. Those are different metrics on other hardware. We have not reproduced them. The release includes calibration code and a measured workspace reconstruction example, while original capture datasets and device SDKs are excluded.

**Reuse boundary.** The [RoboRAS licence](https://github.com/Roboparty/RoboRAS/blob/e5a51c8e72a0383ee62a28a18066a26bfcd2ee75/LICENSE) limits use to non-commercial academic, educational and research purposes under its stated conditions. Keep it a methodological reference. This study uses independent geometry code and includes no RoboParty software, drawings, weights or data.

## Expressive motion

[Human-Humanoid Tools](https://github.com/Roboparty/human-humanoid-tools/blob/b2b6569eae18099a13412ceaa3569b5bff0b531e/README.md) accepts custom robot descriptions and retargets human or robot movement. Its [agent interface](https://github.com/Roboparty/human-humanoid-tools/blob/b2b6569eae18099a13412ceaa3569b5bff0b531e/docs/agent.md) supports scripted calibration, front and side previews, checks tied to specific inputs and small trial runs. Video extraction and physical deployment are outside that agent interface.

Once Kibi has a suitable joint tree, try a wave, a shy head tilt and a reach. Compare each transfer with a hand-authored motion. Check whether the gesture is recognizable, then verify the actual head, ear, arm and cable clearances independently. The [tuning notes](https://github.com/Roboparty/human-humanoid-tools/blob/b2b6569eae18099a13412ceaa3569b5bff0b531e/docs/robot-tuning.md) identify a specific failure where shoulder roll regularization can hold the arms open. Test arms-down and mirrored poses before blaming the mechanical limits. Keep learned balance and whole-body tracking in [Party OS](https://github.com/Roboparty/Party_OS/blob/35cb803c51fc67b18e14a3aa66483fd405348802/README.md) for a later stage. [RoboHome](https://github.com/Roboparty/RoboHome/blob/e7dabeca74e0b20dfd0c79e5a08c483400f842dc/README.md) generates room scenes and task specifications, and its released workflow stops before robot execution.

## Joints, wiring and service access

The [ROMOMO catalogue](https://github.com/Roboparty/ROMOMO/blob/8b63539cd6c67583c90e55fe7f661e65f97225c9/README.md) lists dual encoders, hollow routing on the 2E series and separate rated and peak torque. Its smallest listed RMM module measures 55 × 52 mm. Even its diameter exceeds Kibi's trial 20–30 mm shoulder cap. Its 9 N·m rating and Kibi's 0.031 N·m illustrative static load describe different conditions. Neither establishes a suitable drive for Kibi.

Inspect how the larger modules handle shaft support, cable exits and sensor placement. Compare the [RMM5552 test report](https://github.com/Roboparty/ROMOMO/blob/8b63539cd6c67583c90e55fe7f661e65f97225c9/modules/RMM5552/test/en/RMM5552-2C-Test-Report-V1.0.en.pdf) with a prospective miniature actuator's duty limits before drawing performance conclusions. [RP1 hardware](https://github.com/Roboparty/RP1_hardware/blob/69d03044283d72c5684c0963823eee5213069b10/README.md) pairs assemblies with harness drawings, PCB files and parts lists. For Kibi, include connector bodies, bend allowance and tool access when comparing the installed volumes of a fork, geared servo and nested motor with an outboard yoke.

These links pin the reviewed revisions. The hardware inventory is based on repository listings. Internal CAD details, test-report measurements and compatibility with Kibi remain unverified. Check each component's own terms before importing any assets.
