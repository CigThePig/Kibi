## Kibi upper body. Full comparison

B2 alone passes every gate on the known gestures. The historical gesture is an exploratory replay. Both redesigns pass it. Judged on that gesture alone, A2 would come first on head gap.

| | A2 | B2 | A1 | B1 |
| --- | ---: | ---: | ---: | ---: |
| Result | ✕ fail | ✓ pass | ✕ fail | ✕ fail |
| Smallest head gap with worst errors, mm | 1.80 | 1.62 | 1.80 | -1.24 |
| Hand error, RMS, mm | 1.70 | 0.78 | 4.62 | 4.93 |
| Mass moved by the front axis, g | 11.3 | 31.1 | 11.3 | 24.1 |
| Steps to swap a servo | 9 | 10 | 9 | 10 |
| Parts for both shoulders, CA$ | 297 | 244 | 297 | 234 |
| Beyond PR 1's shoulder width, mm | 0.0 | 11.5 | 0.0 | 10.7 |

**A2 does not pass.** First of 3 findings: wave 0/0 g settle_s never (right_side, sluggish) fail; wave 20/0 g settle_s never (right_side, full play) fail; double_wave 20/0 g settle_s never (right_side, full play) fail.

**A1 does not pass.** First of 40 findings: wave 0/0 g peak_error_deg 12.94 (right_side, sluggish) fail; wave 0/0 g rms_error_deg 4.63 (right_side, sluggish) fail; wave 0/0 g overshoot_deg 5.66 (right_side, lively) fail; wave 0/0 g settle_s never (right_side, full play) fail.

**B1 does not pass.** First of 34 findings: wave 0/0 g peak_error_deg 21.6 (right_side, lively) fail; wave 0/0 g rms_error_deg 7.0 (right_side, lively) fail; wave 0/0 g overshoot_deg 9.5 (right_side, lively) fail; wave 0/0 g saturated_share 0.11 (right_side, lively) fail.

Simulation only. A green job means the calculation finished and its checks agree. It does not mean a design passed.
