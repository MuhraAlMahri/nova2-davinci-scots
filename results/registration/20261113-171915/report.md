# Base registration (2026-11-13 17:32)

## right arm

- base xy [-164.4, 616.6] mm, z -0.3 mm, yaw 5.07 deg, tilt 0.99 deg (config before: xy [-151.0, 575.0], z 0.0, yaw 0.00)
- residuals: rms 8.5 mm, max 16.2 mm (frame_front_knife 4.2, frame_front_gripper 5.8, frame_back_gripper 5.8, frame_back_knife 3.8, pole_front 16.2)
- verdict: OK
  - pole_front: residual 16.2 mm > 10 mm: re-touch it
  - all points but pole_front fit (max 3.2 mm); pole_front is 21 mm off
  - the frame fits but the camera pole does not: the pole is probably on the OTHER side of the frame than the config says (the mirrored layout seen in the photos): fix task.camera_pole / camera

## left arm

- base xy [821.3, 611.6] mm, z 2.8 mm, yaw -0.68 deg, tilt 1.17 deg (config before: xy [836.0, 575.0], z 0.0, yaw 0.00)
- residuals: rms 4.3 mm, max 7.8 mm (frame_front_knife 3.5, frame_front_gripper 1.5, frame_back_gripper 3.0, frame_back_knife 2.6, pole_front 7.8)
- verdict: OK
