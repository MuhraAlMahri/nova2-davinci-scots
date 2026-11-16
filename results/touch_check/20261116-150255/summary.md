# Touch check, right arm (2026-11-16 15:02)

| point | surface z | model tip (world) | model z - surface z | xy off the point | tilt vs held |
|---|---|---|---|---|---|
| sponge_probe_1 | 66 | [337.3, 265.9, 59.8] | **-6.2 mm** | 39.7 mm | 1.9 deg |
| sponge_probe_2 | 66 | [307.5, 257.9, 56.4] | **-9.6 mm** | 29.0 mm | 1.2 deg |
| sponge_probe_3 | 66 | [309.8, 284.2, 52.7] | **-13.3 mm** | 14.8 mm | 3.5 deg |
| sponge_probe_4 | 66 | [321.0, 233.8, 53.9] | **-12.1 mm** | 66.7 mm | 1.8 deg |
| sponge_centre | 66 | [368.5, 277.7, 55.1] | **-10.9 mm** | 29.0 mm | 5.5 deg |
| plate_back_knife | 32 | [314.6, 245.5, 47.2] | **+15.2 mm** | 128.4 mm | 2.7 deg |

Sponge top: model z - real z = -10.4 mm on average (range -13.3 .. -6.2).
Plate top: +15.2 mm. If the plate agrees (~0) but the sponge does not, the sponge top height in the config is off; if both are off by the same amount, the tip / base height is.
