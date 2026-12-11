# Touch check, right arm (2026-12-11 18:08)

| point | surface z | model tip (world) | model z - surface z | xy off the point | tilt vs held |
|---|---|---|---|---|---|
| plate_corner_front_knife | 32 | [240.1, 30.3, 43.7] | **+11.7 mm** | 295.0 mm | 24.9 deg |
| plate_corner_front_gripper | 32 | [440.1, 38.4, 40.6] | **+8.6 mm** | 289.0 mm | 18.3 deg |
| plate_corner_back_gripper | 32 | [434.7, 211.8, 39.1] | **+7.1 mm** | 306.2 mm | 27.1 deg |
| plate_corner_back_knife | 32 | [227.7, 204.5, 40.0] | **+8.0 mm** | 311.5 mm | 31.2 deg |
| plate_tallest | 32 | [331.0, 123.9, 81.4] | **+49.4 mm** | 298.1 mm | 22.6 deg |
| slider_front | 47 | [336.1, 78.1, 51.6] | **+4.6 mm** | 343.2 mm | 24.2 deg |
| slider_back | 47 | [323.6, 189.8, 49.6] | **+2.6 mm** | 233.9 mm | 31.8 deg |
| slider_knife | 47 | [276.4, 115.9, 50.6] | **+3.6 mm** | 316.7 mm | 27.3 deg |
| slider_gripper | 47 | [386.6, 132.1, 50.3] | **+3.3 mm** | 288.7 mm | 26.2 deg |
Plate / table top: +8.8 mm. If it agrees (~0) but the sponge does not, the sponge top height in the config is off; if both are off by the same amount, the tip / base height is.

Plate from the touches: front edge y 31.4, x [237.1, 443.1], back edge y 211.2, yaw 2.3 deg, plate top z 40.9, tallest part [331.0, 123.9, 81.4], slider faces (front / back y, knife / gripper x) {'front': 78.1, 'back': 189.8, 'knife': 276.4, 'gripper': 386.6}.
