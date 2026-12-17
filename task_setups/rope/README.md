# Rope in a clear box

A clear silicone box stands where the sponge stands, on the load-cell plate.
- A black rope runs along the box at mid-height.
- Both of its ends point straight up out of the open top.
- The gripper takes hold of the end on its own side.

## Set-up

| Part | Model | Value |
|---|---|---|
| Box | Bottom and four walls. Each is a tip keep-out and a shaft obstacle, like the load-cell plate | 49 × 35 mm, 41 mm tall (top at z 82), walls 2 mm |
| Rope | Drawn only. It is not a keep-out | 3 mm thick, each end 9 mm from the end wall, sticking out 30 mm above the top |

Every value is a **placeholder**: the box and the rope were not measured.

**Why the rope ends stick out 30 mm.** The keep-outs are inflated by 18.5 mm (the tip-error budget). So over the box the tip may not go below z 100.5. The jaws can only reach a rope end that sticks out above that.

## Task `rope_grasp`

1. The knife stays at its start pose.
2. The gripper comes over the rope's gripper-side end and opens its jaws on the way.
3. It goes straight down until its jaw tips are 6 mm below the top of the rope end (z 106).
4. It closes its jaws.
5. It holds for 2 s.

## Files

| File | Contents |
|---|---|
| `params_rope.yaml` | The setup, laid over `config/params.yaml`: the box, the rope, the task |
| `../../tests/test_rope.py` | Tests: geometry, keep-outs, grasp point above the inflated walls, main config unchanged |

Changes to the existing code do nothing without `task.rope_box`:
- `geometry.rope_box_walls` and `rope_points`: the walls join `platform_boxes`.
- `mjscene`: draws the clear box and the rope instead of the sponge.
- `routes.grasp_routes`: the new `grasp` route.
- `playback`: the jaw close-up says "cut line" only when there is one.

## Results

To reproduce:

```
.venv/bin/python scripts/run_sim.py --setup task_setups/rope/params_rope.yaml --task rope_grasp --robot sim
```

The first run synthesizes both safety controllers, because the keep-outs change. That takes a few minutes.

- **Plan check:** tips at least 79 mm apart, shafts at least 19 mm, keep-outs at least 23 mm; 0 of 166 sub-steps uncertified.
- **Run:** 5.9 s, no monitor failures, no mode changes.
- **End:** the gripper finishes 1.4 mm from the grasp point. The lowest point of its tip was z 105.3.
- **Nearest wall to the gripper tip:** 24.6 mm, the gripper-side wall.

## Limits

- **The rope is not simulated.** It is drawn as a fixed shape, and nothing moves when the jaws close.
- **The rope is not a keep-out.** The knife does not move here, so nothing checks the knife against it.
