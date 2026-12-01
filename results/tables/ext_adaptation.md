**Online wheel-scale adaptation: median position RMSE [mm], 30 paired seeds**

| condition                |   NMPC |   NMPC + wheel RLS |   Kanayama |   Samson / backstepping |   Kinematic SMC |   adapt better [% seeds] |   p (Holm) |
|:-------------------------|-------:|-------------------:|-----------:|------------------------:|----------------:|-------------------------:|-----------:|
| wheel asymmetry 0        |  0.147 |              0.147 |      0.597 |                   0.676 |           0.237 |                       40 |    0.32    |
| wheel asymmetry 0.02     |  2.639 |              0.15  |      1.385 |                   2.169 |           0.389 |                      100 |    1.5e-08 |
| wheel asymmetry 0.05     |  6.592 |              0.186 |      3.163 |                   5.167 |           0.794 |                      100 |    1.5e-08 |
| wheel radius (both) 0.05 |  1.834 |              0.163 |      4.349 |                   2.062 |           1.457 |                      100 |    1.5e-08 |
| wheel radius (both) 0.1  |  3.464 |              0.21  |      9.197 |                   4.242 |           3.072 |                      100 |    1.5e-08 |
| pose noise [m] 0.005     |  3.205 |              3.283 |      2.367 |                   2.977 |           3.716 |                        0 |    1.5e-08 |
| pose noise [m] 0.01      |  6.565 |              6.756 |      4.847 |                   5.901 |           7.146 |                        0 |    1.5e-08 |
| pose noise [m] 0.02      | 14.062 |             14.309 |     12.059 |                  12.248 |          14.086 |                        0 |    1.5e-08 |
