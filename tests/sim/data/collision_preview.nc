(SIM TEST ONLY - intentional collisions. Never run on a machine.)
(Stock 100 x 60 x 20, top center 0,0,0. T1 D33 L50. T2 D2 L10.)
G21 G90 G17
T1 M6
G0 X-80 Y0 Z15
G0 Z-3
G0 X80
G0 Z30
T2 M6
M3
G0 X-55 Y15
G0 Z-12
G1 X10 F200
G0 Z30
M5
M30
