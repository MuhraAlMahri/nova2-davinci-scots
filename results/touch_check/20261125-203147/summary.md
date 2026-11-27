# Touch check, right arm (2026-11-25 20:31)

| point | surface z | model tip (world) | model z - surface z | xy off the point | tilt vs held |
|---|---|---|---|---|---|
| sponge_corner_front_knife | 30 | [308.2, 48.7, 30.8] | **+0.8 mm** | 179.2 mm | 34.5 deg |
| sponge_corner_front_gripper | 30 | [403.5, 45.7, 31.1] | **+1.1 mm** | 181.5 mm | 34.1 deg |
| sponge_corner_back_gripper | 30 | [403.4, 110.0, 29.7] | **-0.3 mm** | 187.2 mm | 29.1 deg |
| sponge_corner_back_knife | 30 | [310.1, 115.8, 27.0] | **-3.0 mm** | 182.3 mm | 29.2 deg |

Sponge top: model z - real z = -0.3 mm on average (range -3.0 .. +1.1).

Sponge from the corners: centre [356.3, 80.0] (config [332.5, 261.0]), top z 29.7 (config 30; corner spread 4.1 mm), yaw -2.7 deg, size [100.4, 71.7] (config [100.0, 70.0]).

Sponge belief updated: mean [340.6, 201.5, 29.9] mm, sigma [1.46, 1.15, 1.15] mm (results/sponge_belief.json).
