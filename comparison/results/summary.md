# MoveIt 2 Time Parameterization Benchmark Summary

- **Robot / Group**: `panda` / `panda_arm` (tip `panda_link8`)
- **OMPL Seed**: `42` | **Matched Sample Period**: `0.004 s` | **Matched Blend Tolerance**: `0.01 rad`
- **Timing**: median of `5` warm runs (after 1 warmup)

Unmodified `moveit_resources_panda_moveit_config/config/joint_limits.yaml` limits:

| Joint | max_vel (rad/s) | max_acc (rad/s^2) | max_jerk (rad/s^3) |
|---|---:|---:|---:|
| `panda_joint1` | 2.175 | 3.75 | 300 |
| `panda_joint2` | 2.175 | 1.875 | 300 |
| `panda_joint3` | 2.175 | 2.5 | 300 |
| `panda_joint4` | 2.175 | 3.125 | 300 |
| `panda_joint5` | 2.61 | 3.75 | 300 |
| `panda_joint6` | 2.61 | 5 | 300 |
| `panda_joint7` | 2.61 | 5 | 300 |

## MoveIt 2 Tutorial Plan 6: OMPL Around Box Obstacle (`plan6_ompl_obstacle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 1.730 | 19 | 0.33 | 29.74/100.00 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 81.1%/81.9% | 100.0%/100.5% | 42.5 (14%) | 5.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 1.730 | 434 | 0.54 | 1.74/4.00 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 84.6%/84.4% | 100.0%/112.8% | 1063.2 (354%) | 27.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 1.730 | 19 | 0.41 | 29.80/100.00 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 81.1%/81.9% | 100.0%/100.5% | 42.5 (14%) | 5.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 1.757 | 434 | 2.93 | 4.00/29.18 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 84.6%/84.4% | 100.0%/112.8% | 1063.2 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.732 | 434 | 2.39 | 4.00/4.00 | yes/yes | 0.00e+00/3.96e-16 | 2.12e+00/2.12e+00 | 84.3%/84.4% | 99.7%/99.7% | 1060.5 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.744 | 437 | 2.50 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.3%/83.2% | 99.8%/99.8% | 255.8 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.744 | 437 | 2.48 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.3%/83.2% | 99.8%/99.8% | 255.8 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 1.730 | 434 | 0.54 | 1.74/4.00 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 84.6%/84.4% | 100.0%/112.8% | 1063.2 (354%) | 27.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 1.757 | 434 | 2.96 | 4.00/29.18 | yes/NO | 2.13e-03/5.82e-17 | 2.13e+00/2.13e+00 | 84.6%/84.4% | 100.0%/112.8% | 1063.2 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.732 | 434 | 2.40 | 4.00/4.00 | yes/yes | 0.00e+00/3.96e-16 | 2.12e+00/2.12e+00 | 84.3%/84.4% | 99.7%/99.7% | 1060.5 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.744 | 437 | 2.44 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.3%/83.2% | 99.8%/99.8% | 255.8 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.732 | 434 | 2.40 | 4.00/4.00 | yes/yes | 0.00e+00/3.96e-16 | 2.12e+00/2.12e+00 | 84.3%/84.4% | 99.7%/99.7% | 1060.5 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.744 | 437 | 2.45 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.3%/83.2% | 99.8%/99.8% | 255.8 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.732 | 434 | 2.40 | 4.00/4.00 | yes/yes | 0.00e+00/3.96e-16 | 2.12e+00/2.12e+00 | 84.3%/84.4% | 99.7%/99.7% | 1060.5 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.744 | 437 | 2.47 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.3%/83.2% | 99.8%/99.8% | 255.8 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5) (`plan6_ompl_scaled_05`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=0.5, acc=0.5
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.485 | 26 | 0.54 | 85.46/100.00 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.7% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.485 | 623 | 0.90 | 1.46/4.00 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/118.6% | 265.8 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.485 | 26 | 0.64 | 85.46/100.00 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.7% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.499 | 623 | 4.30 | 4.00/14.96 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/118.6% | 265.8 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 2.488 | 623 | 3.39 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.3 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 2.504 | 627 | 3.16 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 106.7 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 2.504 | 627 | 3.16 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 106.7 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.485 | 623 | 0.85 | 1.46/4.00 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/118.6% | 265.8 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.499 | 623 | 4.12 | 4.00/14.96 | yes/NO | 1.06e-03/2.91e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/118.6% | 265.8 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.488 | 623 | 3.19 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.3 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.504 | 627 | 3.20 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 106.7 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.488 | 623 | 3.22 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.3 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.504 | 627 | 3.17 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 106.7 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.488 | 623 | 3.27 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.3 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.504 | 627 | 3.17 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 106.7 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path (`plan4_cartesian_triangle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 4)`
- **Raw waypoints**: 77 | **Max raw chord dev**: 0.3879 rad
- **Cartesian fraction achieved**: 100.00%
- **Scaling factors**: vel=1, acc=1
- Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.318 | 25 | 2.20 | 17.88/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.318 | 581 | 2.64 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.318 | 25 | 2.20 | 18.02/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.22 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.964 | 492 | 3.99 | 4.00/4.00 | yes/yes | 0.00e+00/1.05e-15 | 2.23e+00/3.74e+00 | 49.2%/49.1% | 99.6%/99.6% | 2086.9 (696%) | 65.0 | 0.0516 | 25.98 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.976 | 495 | 4.45 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 48.6%/48.6% | 99.7%/99.7% | 288.8 (96%) | 28.4 | 0.0516 | 26.13 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.672 | 419 | 14.23 | 4.00/4.00 | yes/yes | 0.00e+00/1.51e-18 | 0.00e+00/1.13e-13 | 55.7%/55.7% | 99.7%/99.7% | 297.5 (99%) | 31.4 | 0.0954 | 44.46 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.318 | 581 | 2.61 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.06 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.364 | 592 | 5.44 | 4.00/4.00 | yes/yes | 0.00e+00/5.17e-15 | 2.65e+00/3.39e+00 | 48.2%/48.3% | 100.0%/100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.528 | 633 | 20.19 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 41.8%/41.8% | 99.6%/99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.248 | 563 | 4.00 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.54e+00/0.00e+00 | 49.0%/49.0% | 100.0%/100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.252 | 564 | 8.37 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 47.8%/47.8% | 99.9%/99.9% | 298.3 (99%) | 32.4 | 0.0081 | 4.39 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.196 | 550 | 12.92 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.53e+00/0.00e+00 | 52.9%/52.9% | 99.7%/99.7% | 991.7 (331%) | 48.2 | 0.0094 | 5.88 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.332 | 584 | 28.96 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 52.9%/52.9% | 99.8%/99.7% | 297.5 (99%) | 37.4 | 0.0092 | 5.65 | yes/yes |

## OMPL RRTConnect Around Central Pillar (vegam_moveit Demo) (`ompl_pillar_avoidance`)

- **Source**: `vegam_moveit/demo/plan_demo.py (left -> right around pillar)`
- **Raw waypoints**: 33 | **Max raw chord dev**: 1.6409 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT [-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at (0.55, 0.0, 0.45)).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 3.136 | 33 | 1.17 | 36.36/100.00 | yes/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 100.0%/100.6% | 56.3 (19%) | 9.0 | 0.0148 | 1.94 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 3.136 | 786 | 1.66 | 0.36/4.00 | yes/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 100.4%/116.0% | 1457.0 (486%) | 43.1 | 0.0187 | 3.30 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 3.136 | 33 | 1.29 | 36.38/100.00 | yes/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 100.0%/100.6% | 56.3 (19%) | 9.0 | 0.0148 | 1.94 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 3.186 | 786 | 6.33 | 4.00/50.01 | NO/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 1281.0%/1281.0% | 11071.8 (3691%) | 290.6 | 0.0187 | 3.30 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 3.048 | 763 | 3.92 | 4.00/4.00 | yes/yes | 0.00e+00/1.02e-15 | 2.81e+00/3.74e+00 | 99.9%/99.9% | 99.8%/99.8% | 1338.1 (446%) | 31.8 | 0.0526 | 12.50 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 3.064 | 767 | 3.97 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/9.74e-14 | 99.9%/99.9% | 99.8%/99.8% | 274.0 (91%) | 12.6 | 0.0526 | 12.57 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 3.012 | 754 | 14.73 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/6.50e-13 | 99.9%/99.9% | 99.7%/99.7% | 297.4 (99%) | 15.6 | 0.0688 | 23.64 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 3.157 | 791 | 1.64 | 0.94/4.00 | yes/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 100.0%/117.4% | 1408.1 (469%) | 41.6 | 0.0040 | 0.60 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 3.206 | 791 | 6.45 | 4.00/50.04 | NO/NO | 2.82e-03/1.28e-16 | 2.82e+00/3.75e+00 | 100.0%/100.0% | 1281.0%/1281.0% | 11071.8 (3691%) | 289.5 | 0.0040 | 0.60 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 3.148 | 788 | 4.17 | 4.00/4.00 | yes/yes | 0.00e+00/5.88e-15 | 2.81e+00/3.74e+00 | 99.9%/99.9% | 99.8%/99.8% | 1072.1 (357%) | 26.4 | 0.0051 | 0.91 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 3.168 | 793 | 4.32 | 4.00/4.00 | yes/yes | 0.00e+00/1.49e-16 | 0.00e+00/2.86e-13 | 99.9%/99.9% | 99.8%/99.7% | 273.7 (91%) | 12.6 | 0.0052 | 0.90 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 3.148 | 788 | 4.14 | 4.00/4.00 | yes/yes | 0.00e+00/5.88e-15 | 2.81e+00/3.74e+00 | 99.9%/99.9% | 99.8%/99.8% | 1072.1 (357%) | 26.4 | 0.0051 | 0.91 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 3.168 | 793 | 4.31 | 4.00/4.00 | yes/yes | 0.00e+00/1.49e-16 | 0.00e+00/2.86e-13 | 99.9%/99.9% | 99.8%/99.7% | 273.7 (91%) | 12.6 | 0.0052 | 0.90 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 3.168 | 793 | 10.91 | 4.00/4.00 | yes/yes | 0.00e+00/1.43e-15 | 2.81e+00/3.74e+00 | 99.6%/99.6% | 99.8%/99.8% | 1057.3 (352%) | 35.1 | 0.0070 | 4.70 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 3.172 | 794 | 18.40 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.90e-13 | 99.9%/99.9% | 99.8%/99.7% | 297.5 (99%) | 19.2 | 0.0070 | 4.70 | yes/yes |

## 180-deg Joint Reversal (cf. MoveIt 2 #2600) (`issue2600_reversal`)

- **Source**: `Inspired by moveit/moveit2#2600`
- **Raw waypoints**: 11 | **Max raw chord dev**: 0.5000 rad
- **Scaling factors**: vel=1, acc=1
- 11-waypoint U-turn path on panda_joint1 (0.0 -> +0.5 -> 0.0 rad) with other joints held at 'ready'. Tests corner/reversal handling and acceleration limits.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.1, dt=0.004) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.1, dt=0.1) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.1, dt=0.004) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.312 | 329 | 2.49 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 3.73e+00/0.00e+00 | 55.5%/55.5% | 99.4%/99.4% | 1621.5 (541%) | 51.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.324 | 332 | 2.78 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 54.2%/54.2% | 99.9%/99.9% | 298.1 (99%) | 21.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.324 | 332 | 10.86 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 54.9%/54.9% | 99.4%/99.3% | 297.6 (99%) | 25.0 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.01, dt=0.004) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.452 | 364 | 2.77 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.464 | 367 | 2.64 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.452 | 364 | 2.77 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.464 | 367 | 2.64 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.456 | 365 | 6.59 | 4.00/4.00 | yes/yes | 0.00e+00/3.62e-15 | 3.74e+00/3.74e+00 | 61.9%/61.9% | 99.7%/99.7% | 1869.1 (623%) | 52.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.464 | 367 | 12.44 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.9%/60.9% | 99.9%/99.6% | 298.0 (99%) | 23.5 | 0.0000 | 0.00 | yes/yes |
