"""The reference posture for the JVRC humanoid.

`jvrc_description` with a free-flyer root joint has `model.nq == 51`: 7 for
the free flyer, then one per joint. Only the first 19 are non-zero (the free
flyer plus the two legs); the rest is zero padding for the upper body.

Kept as decimal literals rather than a .npy so it stays reviewable in a diff.
Do not reformat or round these: the CoM height is derived from this vector,
and that height feeds every entry of the MPC's Pzu/Pzs matrices.
"""

import numpy as np

JVRC_Q_REF = np.array([
    8.29756125e-02,
    -9.10813747e-05,
    8.69033893e-03,
    7.94971455e-05,
    -2.00299738e-03,
    -5.32537164e-06,
    9.99997991e-01,
    -1.82130515e-02,
    -7.96762498e-05,
    -2.81783003e-05,
    3.98387475e-01,
    -3.01838539e-05,
    -3.88145027e-01,
    -1.79387328e-02,
    -4.68154345e-05,
    -3.64688202e-05,
    3.97755529e-01,
    -6.64565981e-05,
    -3.87904610e-01,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
    0.00000000e00,
])
