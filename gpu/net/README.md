# cloth.net

**For non-commercial use only.** This file was trained on from NeDO's published weights. Their author asks that those be
treated as non-commercial, for research only, because of the motion data they were trained on:
https://github.com/zhojyu/nedo/issues/3. The code around it is under Apache-2.0. This file is not.

113,574 numbers in half precision, the same small network that NeDO uses (one layer of width 96).

It started as NeDO's checkpoint of 2026-12-08 (https://github.com/zhojyu/nedo) and was trained on for
200,000 passes on small scenes of our own: sheets, wings with battens, and rubber, at 300 to 2,400 steps a second,
with NeDO's own way of training (the energy of the step is the loss, no examples to copy). That took 40 minutes on an RTX 3090.

Distance from the exact motion over half a second (the batten 0.6 s), typical and worst, in millimeters, at 1,500 steps a second and three passes:

| motion | NeDO, 2026-12-08 | NeDO, 2026-12-28 | this one |
|---|---|---|---|
| silk, 300 mm, swinging | 24 / 49 | 18 / 38 | 10 / 18 |
| canvas, 300 mm, swinging | 45 / 75 | 26 / 66 | 14 / 27 |
| wooden batten | 5.5 / 12 | 8.3 / 20 | 3.1 / 6.9 |
| silk with threads far too stiff for the step | 85 / 144 | 34 / 89 | 101 / 218 |

The last row is why `Settings::threads` picks the stiffness from the step: beyond that, this network is worse than theirs.
