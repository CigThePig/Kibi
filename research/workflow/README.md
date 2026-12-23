# Workflow research · December 2026

[Project overview](../../README.md) · [Research report](Kibi-Workflow.pdf) · [Offline diagram](Kibi-Reach.html) · [Motion study](out/Kibi-Reach.mp4) · [Source register](sources.json)

The report covers the shoulder study on pages 2–7, tool selection and architecture on pages 8–14, and mobile review, verification and implementation planning on pages 15–20. The command examples in the report are proposals. Use the actual replay instructions below for the included experiments.

## Scope

The experiments test tools and verification methods. Their inputs are intentionally small, separate and sometimes physically impossible. The robot is a research concept. No files are recommended for production, fabrication, powering a device or use by a child. The STEP file contains just two ideal hollow cylinders. No detailed bearings, heat paths, cable travel, assembly or hardware limits have been established.

The broad head and rounded shoulders are visual preferences. The experiment sizes are explicit assumptions independent of image pixels. In the front view +X points outward at the right shoulder, +Y forward and +Z up. Outward on the left side is reversed. Angles are in degrees for reports. MuJoCo uses radians in memory and lengths in metres. CAD and the search CSV use mm.

## Replay for an engineering agent

Use Linux and Python 3.12.16. From this directory (research/workflow) in a fresh Python environment, install the dependencies and use a new output directory. Run without Python optimization so validation assertions execute.

    python -m pip install -r requirements.txt
    python replay.py ../kibi-results

This covers geometry, contact, static torque, constrained search and thermal calculations. The requirement pins are the main installed versions. They are not a full transitive lock. A new machine installation has not been validated. To include electronics and mobile checks, supply KiCad CLI 10.0.8 on PATH, libngspice.so.0 on the library path and a compatible Chromium. With normal Playwright installations use its default Chromium, otherwise set BROWSER to the executable path.

    python replay.py ../kibi-full --full

To include movie generation add --video and provide FFmpeg with libx264. Diagnostics and output go into the new directory. Replay intentionally refuses an existing directory. Check every line marked DIFFERS in the summary. The harness exits nonzero for script failures. Exact JSON differences are reported separately to allow inspection of small numeric and version differences.

The session used CadQuery 2.7.0, OCCT via cadquery-ocp 7.8.1.1.post1, MuJoCo 3.3.7, scikit-fem 11.0.0, NumPy 2.3.5, SciPy 1.17.0, KiCad CLI 10.0.8, the ngspice shared object libngspice.so.0.0.12, Playwright 1.62.0, Chromium 141.0.7390.0 from @sparticuz/chromium 141.0.0 and FFmpeg 7.1.6. The environment-specific browser was used only for the bundled local page. Use an isolated, unprivileged environment for these test scripts. Do not open untrusted content with the browser test.

The full replay, excluding movie capture, ran in a new output directory within the same cloud environment. See [the original run log](replay-reference.txt). Each JSON summary matched exactly. This does not test a new OS, a GitHub runner or physical Android. Do not compare raw STEP, KiCad UUIDs, timestamps, timing logs or video bytes as regression criteria.

## Reproducing the published snapshot

Run `sha256sum -c SHA256SUMS` from this directory to check the published files. Checksums describe this public edition, which has a revised introduction, neutral PDF attribution and two corrected PDF glyphs. The experimental scripts, inputs and captured results are unchanged. Run the replay into a separate directory so the reference files remain available for comparison.

The December 22 import check ran all eight scripts with `--full` in a second workspace. All seven summary JSON files matched the saved values exactly. Movie encoding was excluded. These checks used a cloud workspace and emulated mobile viewports. Running the workflow on GitHub Actions and reviewing it on a physical phone remain to be tested.

## Evidence map

- ring.py generates two CAD envelopes, measures clearance, reloads STEP and intersects a 6 mm straight link with the ring. The contact test uses a separate 2 mm radius probe, not the inner motor. See out/ring_result.json, out/contacts.csv and the six MJCF files. In the CSV, 0 means one mesh and −64 means a second, inward-shifted 64 box approximation. Grid rows exclude four challenge poses which appear in the JSON. A negative result here means a missed contact only relative to the specified radial geometry.
- arm.py checks the two gravity derivatives at 37 × 31 angles and nine mass pairs. See out/static.csv and out/arm_result.json. Its separate head model is a 96 × 64 × 80 mm rectangular exclusion with a side overhang and edge height relative to the pivot. No torso or moving head is simulated. The contact angle in degrees is 90 + atan2(height, overhang) − asin(radius / hypot(height, overhang)), with angular terms converted to degrees.
- search.py sweeps all integer edge heights 15 through 25 and overhangs 12 through 20. It tests the eight extreme combinations of assumed shifts at 120 degrees. Worst-case signed projection is compared with CAD distance clamped at zero for intersecting solids. Positive distances are real gaps in these shapes. Negative projection values are not minimum translation distances in a general assembly. The regression at the bottom reproduces the wrong rotation-axis fixture.
- board.py tests connected traces on separate nets, then crosses them. It checks for the specific tracks_crossing result at error level. bare.py retains the misleading unanchored case and includes warnings. A nonzero KiCad exit is expected for intentionally bad cases. The replay wrapper records and compares KiCad summaries, not all individual board data. No board has been designed or approved.
- supply.py calls a Linux ngspice shared library on out/rail.cir. Values and residuals are in out/supply.json. This is an RC test without a motor or controller.
- thermal.py solves an ideal 2D ring with fixed inner and outer temperatures, unit difference, insulated ends and constant conductivity. It checks radial heat flow against 2πkL / ln(25/15) and records mesh convergence. The mesh is made analytically, not from the STEP export.
- preview.py automates preset and layout checks. movie.py scripts the same diagram for a silent video. Changing sliders recalculates a formula only. The HTML never invokes CAD, the cloud or physical hardware. The solid check and the interactive calculation share assumptions. The white dot is the tip. The dashed outline is the arm at first contact. The diagram represents Kibi’s right side as seen from behind or mirrored for readability.
- proposed-record.json is an example for later design work. sources.json is a keyed source register for the PDF. The reports are a research snapshot, not a validated component database.

## Priorities for the next session

Create one revisioned model and connect the first failing reach test, a corrected variant and its review. Keep the observer separate. Repeat from a clean hosted runner and confirm owner access from Android. Only then spend effort on a second drive or a viewer. Retain manual control over spending, publication and physical operations.
