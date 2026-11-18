# Touch check, left arm (2026-11-18 17:05)

| point | surface z | model tip (world) | model z - surface z | xy off the point | tilt vs held |
|---|---|---|---|---|---|
| sponge_hold_t6 | 56 | [376.3, 279.3, 63.4] | **+7.4 mm** | 27.7 mm | 11.1 deg |
| sponge_hold_front | 56 | [374.8, 257.6, 56.2] | **+0.2 mm** | 29.3 mm | 10.8 deg |
| sponge_hold_back | 56 | [370.6, 288.2, 59.0] | **+3.0 mm** | 35.4 mm | 7.6 deg |
| sponge_centre | 56 | [348.8, 259.5, 58.1] | **+2.1 mm** | 26.9 mm | 9.6 deg |
| plate_back_gripper | 32 | [381.1, 287.8, 58.0] | **+26.0 mm** | 89.1 mm | 12.2 deg |

Sponge top: model z - real z = +3.2 mm on average (range +0.2 .. +7.4).
Plate top: +26.0 mm. If the plate agrees (~0) but the sponge does not, the sponge top height in the config is off; if both are off by the same amount, the tip / base height is.
