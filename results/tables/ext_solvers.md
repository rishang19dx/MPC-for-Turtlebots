**NMPC-CBF solver comparison (serial, idle laptop CPU), obstacle scenarios**

| solver                                    |   success % |   RMSE median [mm] |   solve median [ms] |   p95 |   p99 |   max |   > 100 ms [%] |
|:------------------------------------------|------------:|-------------------:|--------------------:|------:|------:|------:|---------------:|
| IPOPT (interpreted, as in the main study) |         100 |              113.2 |                 5.4 |   9.9 |  12.9 |    76 |            0   |
| IPOPT + JIT-compiled C                    |         100 |              113.2 |                 4.7 |   8.5 |  11.1 |    70 |            0   |
| SQP-RTI, qpOASES                          |          55 |              712.8 |                 9.9 |  57.5 |  88.2 |   149 |            0.5 |
| SQP-RTI, OSQP                             |          60 |              817.4 |                14.2 |  24.8 |  25.3 |    39 |            0   |
