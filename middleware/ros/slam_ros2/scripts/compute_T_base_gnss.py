#!/usr/bin/env python3

import numpy as np

np.set_printoptions(precision=4, suppress=True)


T_base_fixposition = np.array(
    [
        [1.000, 0.000, 0.000, 0.1330],
        [0.000, -1.000, 0.000, -0.0000],
        [0.000, 0.000, -1.000, -0.0800],
        [0.000, 0.000, 0.000, 1.0000],
    ],
    dtype=float,
)

T_fixposition_gnss1 = np.array(
    [
        [1.000, 0.000, 0.000, -0.0180],
        [0.000, 1.000, 0.000, -0.0652],
        [0.000, 0.000, 1.000, -0.1695],
        [0.000, 0.000, 0.000, 1.0000],
    ],
    dtype=float,
)

T_fixposition_gnss2 = np.array(
    [
        [1.000, 0.000, 0.000, -0.2480],
        [0.000, 1.000, 0.000, 0.0648],
        [0.000, 0.000, 1.000, -0.1695],
        [0.000, 0.000, 0.000, 1.0000],
    ],
    dtype=float,
)

T_base_gnss1 = T_base_fixposition @ T_fixposition_gnss1
T_base_gnss2 = T_base_fixposition @ T_fixposition_gnss2

print("T_base_gnss1:\n", T_base_gnss1)
print("T_base_gnss2:\n", T_base_gnss2)
