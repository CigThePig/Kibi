# First physical checks

**Does the unpowered assembly match the model?** Start with B2. The CAD assumes a bonded gear seat, two supported yaw servo tabs and a stationary neck socket. Contact alone does not establish strength. No hardware or measurements exist yet.

## Check the drive interfaces

Use the STEP files from the corrected full comparison. Replace powered servos with dimensionally matched, lockable dummy units. Record the part revision, actual dimensions and any interference before trying motion.

1. Check that the B2 front gear seats on the 10 mm diameter tube over the full 2.8 mm face width. Mark both surfaces and check the contact pattern on disassembly.
2. Check that both neck servo tabs sit on the head rails and the output enters the stationary socket by 2.8 mm. Measure lost motion separately at the shell and socket.
3. Sweep the shoulder by hand with the drive released. Measure the smallest gap to the fixed boss at the clamp screw and drive plate. Nominal gaps are 0.50 and 0.40 mm respectively. If the measured minimum minus measurement uncertainty is below 0.30 mm, clearance remains unconfirmed.

## Separate pivot placement from hand deflection

The simulated 1 mm fore/aft allowance moves the **entire shoulder relative to the head**. The 1.3 mm sensitivity case moves the same assembly. A hand can also move because the yoke bends or the drive has play. Treat these as separate readings.

1. Clamp the cassette to a plate. Index the head at 0° and ±26°. Use a 2 mm zero pin at the actual side-axis hole radius, 5.4 mm for B2 or 7.6 mm for A2. The experiment's 10 mm example is provisional. Measure the actual angular repeatability against the assumed ±1.5°.
2. Lock the arm at 120° side elevation and 0° front angle with a separate stop. Locate the shoulder pivot relative to the neck datum, then the hand relative to that pivot. Use a dial gauge or calibrated, fixed side view with reference marks in the measurement plane. Include scale and repeatability in the uncertainty.
3. With no applied force, reseat the assembly ten times. Compare the pivot offsets to the 1 mm allowance. Record the hand position and the smallest head gap at both yaw stops.
4. Apply a 5 g weight through a line fore and aft at the hand for ten pairs, then 20 g for five pairs. For each trial, subtract the change at the pivot from the change at the hand. Record this relative motion separately. Check zero after unloading. If the drive can move, the reading includes backlash.
5. Report any offset whose uncertainty crosses the allowance as unresolved. Excessive pivot offset calls for a new clearance run. Relative hand motion needs a compliance or play model before it can affect a ranking. The passive test cannot establish powered settling.

Copy [template.csv](template.csv) to a dated file and retain the photographs. Record distances in mm. Leave unmeasured fields empty. Keep simulated values out of the measurements.
