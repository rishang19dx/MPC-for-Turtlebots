**Moving obstacles: two obstacles crossing a random spline, 30 seeds per speed band**

| obstacle speed   | controller                   |   success % |   collisions % |   min clearance med [cm] |   final error med [cm] |
|:-----------------|:-----------------------------|------------:|---------------:|-------------------------:|-----------------------:|
| 5-10 cm/s        | NMPC-CBF + prediction        |          90 |             10 |                      2.9 |                    0   |
| 5-10 cm/s        | NMPC-CBF (static assumption) |          93 |              7 |                      1.4 |                    0   |
| 5-10 cm/s        | Kanayama + CBF-QP            |          83 |              3 |                      9.6 |                    0.5 |
| 5-10 cm/s        | Samson + CBF-QP              |          67 |              7 |                      9.5 |                    4   |
| 5-10 cm/s        | SMC + CBF-QP                 |          60 |             10 |                      9.9 |                    5.6 |
| 10-15 cm/s       | NMPC-CBF + prediction        |          97 |              3 |                      3.3 |                    0   |
| 10-15 cm/s       | NMPC-CBF (static assumption) |          43 |             57 |                      0.3 |                  120.4 |
| 10-15 cm/s       | Kanayama + CBF-QP            |          87 |             13 |                      8.8 |                    0   |
| 10-15 cm/s       | Samson + CBF-QP              |          67 |             20 |                      7.1 |                    1.5 |
| 10-15 cm/s       | SMC + CBF-QP                 |          67 |             20 |                      8   |                    0.8 |
