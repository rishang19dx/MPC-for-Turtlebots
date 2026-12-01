**Trajectory tracking vs path following (MPCC), 30 seeds per scenario**

| scenario                 | controller            |   success % |   collisions |   path err mean [mm] |   path err away from obstacles [mm] |   path err max [mm] |   time to goal - T_ref [s] | p (Holm, away-from-obstacle error)   |
|:-------------------------|:----------------------|------------:|-------------:|---------------------:|------------------------------------:|--------------------:|---------------------------:|:-------------------------------------|
| random spline + 2 obst.  | tracking NMPC         |         100 |            0 |                 24.6 |                                 0.4 |                 260 |                       -1.2 |                                      |
|                          | MPCC (path following) |          93 |            0 |                 45   |                                13.3 |                 260 |                       -0.7 | $<$0.001                             |
| point-to-point + 2 obst. | tracking NMPC         |         100 |            0 |                 48.4 |                                 1.7 |                 260 |                       -1.2 |                                      |
|                          | MPCC (path following) |          67 |            0 |                 86.3 |                                42.9 |                 234 |                       -1.2 | $<$0.001                             |
| random spline, no obst.  | tracking NMPC         |         100 |            0 |                  0.2 |                                 0.2 |                   1 |                       -1.2 |                                      |
|                          | MPCC (path following) |         100 |            0 |                  3.2 |                                 3.2 |                  23 |                       -1.2 | $<$0.001                             |
