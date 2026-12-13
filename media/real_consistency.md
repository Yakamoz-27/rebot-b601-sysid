# Ripple compensation each joint needs, estimated from each real run (1st harmonic, N*m at phase)

Runs used different compensations; agreement between them means the estimate is real.

| run | J1 used -> needed | J2 used -> needed | J3 used -> needed | J4 used -> needed | J5 used -> needed | J6 used -> needed |
|---|---|---|---|---|---|---|
| random429_start | 0.600 -> 0.684 at +16 | 0.382 -> 0.495 at -16 | 0.218 -> 0.126 at -54 | 0.152 -> 0.133 at +61 | 0.000 -> 0.066 at +39 | 0.175 -> 0.032 at -103 |
| random429_ff | 0.600 -> 0.720 at +15 | 0.382 -> 0.528 at -16 | 0.218 -> 0.126 at -58 | 0.152 -> 0.142 at +58 | 0.000 -> 0.066 at +43 | 0.175 -> 0.052 at -89 |
| random431_ripple_old | 0.600 -> 0.680 at +15 | 0.382 -> 0.496 at -15 | 0.218 -> 0.102 at -52 | 0.152 -> 0.141 at +61 | 0.000 -> 0.070 at +38 | 0.175 -> 0.030 at -53 |
| random431_ripple_new | 0.698 -> 0.687 at +15 | 0.498 -> 0.462 at -16 | 0.115 -> 0.099 at -63 | 0.139 -> 0.112 at +53 | 0.068 -> 0.067 at +24 | 0.029 -> 0.042 at -55 |
| xline_no_h6 | 0.698 -> 0.778 at +13 | 0.498 -> 0.548 at -14 | 0.115 -> 0.085 at -64 | 0.139 -> 0.152 at +58 | - | - |
| xline_h6 | 0.698 -> 0.768 at +15 | 0.498 -> 0.552 at -13 | 0.115 -> 0.087 at -59 | 0.139 -> 0.159 at +61 | - | - |
| common450_v25 | 0.698 -> 0.788 at +15 | 0.498 -> 0.653 at -14 | 0.115 -> 0.088 at -82 | 0.139 -> 0.172 at +61 | 0.068 -> 0.075 at +14 | 0.029 -> 0.072 at -64 |
| common450_v34 | 0.698 -> 0.755 at +15 | 0.498 -> 0.603 at -13 | 0.115 -> 0.088 at -67 | 0.139 -> 0.155 at +57 | 0.068 -> 0.067 at +16 | 0.029 -> 0.073 at -75 |

Bootstrap over runs (resampling whole runs): needed amplitude, mean +- std [5 %-95 %]:

- J1: 0.734 +- 0.013 [0.714-0.750] N*m
- J2: 0.547 +- 0.018 [0.513-0.575] N*m
- J3: 0.098 +- 0.005 [0.091-0.106] N*m
- J4: 0.146 +- 0.006 [0.138-0.154] N*m
- J5: 0.067 +- 0.001 [0.066-0.069] N*m
- J6: 0.050 +- 0.008 [0.035-0.059] N*m
