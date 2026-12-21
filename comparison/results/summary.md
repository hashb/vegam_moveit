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
| TOTG (tol=0.1, dt=0.1) | OK | 1.730 | 19 | 0.30 | 30.39/100.00 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 81.0%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 1.730 | 434 | 0.54 | 2.39/4.00 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.1% | 1061.7 (354%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 1.730 | 19 | 0.39 | 30.41/100.00 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 81.0%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 1.758 | 434 | 2.95 | 4.00/30.06 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.1% | 1061.7 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.732 | 434 | 2.30 | 4.00/4.00 | yes/yes | 0.00e+00/1.20e-15 | 2.12e+00/2.12e+00 | 84.2%/84.3% | 99.8%/99.8% | 1059.7 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.744 | 437 | 2.49 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.744 | 437 | 2.46 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 1.730 | 434 | 0.53 | 2.39/4.00 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.1% | 1061.7 (354%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 1.758 | 434 | 2.93 | 4.00/30.06 | yes/NO | 2.12e-03/1.85e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.1% | 1061.7 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.732 | 434 | 2.37 | 4.00/4.00 | yes/yes | 0.00e+00/1.20e-15 | 2.12e+00/2.12e+00 | 84.2%/84.3% | 99.8%/99.8% | 1059.7 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.744 | 437 | 2.50 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.732 | 434 | 2.36 | 4.00/4.00 | yes/yes | 0.00e+00/1.20e-15 | 2.12e+00/2.12e+00 | 84.2%/84.3% | 99.8%/99.8% | 1059.7 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.744 | 437 | 2.47 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.732 | 434 | 2.37 | 4.00/4.00 | yes/yes | 0.00e+00/1.20e-15 | 2.12e+00/2.12e+00 | 84.2%/84.3% | 99.8%/99.8% | 1059.7 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.744 | 437 | 2.50 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5) (`plan6_ompl_scaled_05`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=0.5, acc=0.5
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.486 | 26 | 0.48 | 85.90/100.00 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.9% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.486 | 623 | 0.86 | 1.90/4.00 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/123.1% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.486 | 26 | 0.67 | 85.91/100.00 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.9% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.499 | 623 | 4.39 | 4.00/14.73 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/123.1% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 2.488 | 623 | 3.17 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.0 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 2.504 | 627 | 3.25 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.8% | 106.5 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 2.504 | 627 | 3.23 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.8% | 106.5 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.486 | 623 | 0.88 | 1.90/4.00 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/123.1% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.499 | 623 | 4.45 | 4.00/14.73 | yes/NO | 1.06e-03/1.43e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/123.1% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.488 | 623 | 3.12 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.0 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.504 | 627 | 3.22 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.8% | 106.5 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.488 | 623 | 3.15 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.0 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.504 | 627 | 3.20 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.8% | 106.5 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.488 | 623 | 3.15 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 265.0 (88%) | 9.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.504 | 627 | 3.18 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.8% | 106.5 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path (`plan4_cartesian_triangle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 4)`
- **Raw waypoints**: 77 | **Max raw chord dev**: 0.3879 rad
- **Cartesian fraction achieved**: 100.00%
- **Scaling factors**: vel=1, acc=1
- Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.318 | 25 | 2.10 | 17.88/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.318 | 581 | 2.47 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.318 | 25 | 2.19 | 18.02/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.18 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.964 | 492 | 3.88 | 4.00/4.00 | yes/yes | 0.00e+00/4.19e-15 | 2.23e+00/3.74e+00 | 49.4%/49.3% | 99.6%/99.6% | 2128.9 (710%) | 66.9 | 0.0516 | 25.99 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.976 | 495 | 3.98 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 48.4%/48.4% | 99.8%/99.8% | 285.5 (95%) | 27.3 | 0.0518 | 26.09 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.672 | 419 | 9.36 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 55.7%/55.7% | 99.8%/99.8% | 297.6 (99%) | 30.4 | 0.0955 | 44.43 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.318 | 581 | 2.50 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.27 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.376 | 595 | 5.65 | 4.00/4.00 | yes/yes | 0.00e+00/5.34e-15 | 2.64e+00/3.38e+00 | 47.0%/47.0% | 99.8%/99.8% | 742.1 (247%) | 95.2 | 0.0014 | 0.75 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.540 | 636 | 19.84 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 41.8%/41.8% | 99.6%/99.6% | 297.2 (99%) | 58.7 | 0.0013 | 0.77 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.252 | 564 | 4.11 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.54e+00/0.00e+00 | 49.0%/48.9% | 99.7%/99.7% | 1929.4 (643%) | 81.1 | 0.0081 | 4.52 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.260 | 566 | 4.95 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 47.6%/47.6% | 99.6%/99.6% | 296.9 (99%) | 30.2 | 0.0082 | 4.50 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.200 | 551 | 13.58 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.49e+00/0.00e+00 | 52.7%/52.7% | 99.8%/99.8% | 1343.7 (448%) | 51.4 | 0.0092 | 5.67 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.340 | 586 | 25.72 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.30e-13 | 52.9%/52.9% | 99.9%/99.9% | 298.3 (99%) | 36.6 | 0.0091 | 5.69 | yes/yes |

## OMPL RRTConnect Around Central Pillar (vegam_moveit Demo) (`ompl_pillar_avoidance`)

- **Source**: `vegam_moveit/demo/plan_demo.py (left -> right around pillar)`
- **Raw waypoints**: 34 | **Max raw chord dev**: 1.0426 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT [-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at (0.55, 0.0, 0.45)).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 3.457 | 36 | 1.53 | 57.46/100.00 | yes/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 100.0%/100.4% | 67.9 (23%) | 10.2 | 0.0082 | 1.51 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 3.457 | 866 | 2.16 | 1.46/4.00 | yes/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 100.1%/114.3% | 1697.7 (566%) | 52.9 | 0.0143 | 3.17 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 3.457 | 36 | 1.78 | 57.48/100.00 | yes/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 100.0%/100.4% | 67.9 (23%) | 10.2 | 0.0082 | 1.51 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 3.503 | 866 | 7.43 | 4.00/46.20 | NO/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 2142.0%/2391.8% | 19143.9 (6381%) | 375.0 | 0.0143 | 3.17 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 3.056 | 765 | 4.38 | 4.00/4.00 | yes/yes | 0.00e+00/6.20e-15 | 1.87e+00/3.39e+00 | 99.9%/99.9% | 99.8%/99.8% | 894.0 (298%) | 24.5 | 0.0685 | 50.59 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 3.072 | 769 | 4.14 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.8% | 271.8 (91%) | 11.5 | 0.0686 | 50.69 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 3.024 | 757 | 9.84 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 99.9%/99.9% | 99.8%/99.7% | 279.9 (93%) | 12.9 | 0.0714 | 46.77 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 3.485 | 873 | 1.96 | 0.61/4.00 | yes/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 100.0%/114.3% | 1697.7 (566%) | 52.1 | 0.0037 | 3.27 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 3.530 | 873 | 7.17 | 4.00/45.29 | NO/NO | 1.87e-03/1.54e-16 | 1.88e+00/3.40e+00 | 100.0%/100.0% | 1253.9%/1253.9% | 10818.3 (3606%) | 228.3 | 0.0037 | 3.27 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 3.300 | 826 | 4.38 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.87e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.9% | 912.9 (304%) | 36.5 | 0.0103 | 10.27 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 3.316 | 830 | 5.10 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/7.18e-13 | 100.0%/100.0% | 99.9%/99.9% | 272.1 (91%) | 14.5 | 0.0103 | 10.09 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 3.300 | 826 | 4.41 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.87e+00/0.00e+00 | 99.9%/99.9% | 99.9%/99.9% | 912.9 (304%) | 36.5 | 0.0103 | 10.27 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 3.316 | 830 | 4.99 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/7.18e-13 | 100.0%/100.0% | 99.9%/99.9% | 272.1 (91%) | 14.5 | 0.0103 | 10.09 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 3.296 | 825 | 10.92 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.86e+00/0.00e+00 | 99.6%/99.6% | 99.9%/99.9% | 1136.9 (379%) | 40.5 | 0.0107 | 11.27 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 3.292 | 824 | 12.44 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 99.9%/99.9% | 298.2 (99%) | 17.1 | 0.0104 | 11.51 | yes/yes |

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
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.312 | 329 | 2.46 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 3.73e+00/0.00e+00 | 54.9%/54.8% | 99.5%/99.5% | 1270.7 (424%) | 44.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.324 | 332 | 2.51 | 4.00/4.00 | yes/yes | 0.00e+00/6.79e-19 | 0.00e+00/1.55e-13 | 54.6%/54.6% | 99.8%/99.8% | 297.8 (99%) | 23.2 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.324 | 332 | 6.65 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 54.5%/54.5% | 99.8%/99.8% | 297.7 (99%) | 22.3 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.01, dt=0.004) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.452 | 364 | 2.63 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.464 | 367 | 2.66 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.452 | 364 | 2.62 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.464 | 367 | 2.66 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.456 | 365 | 6.49 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 3.72e+00/0.00e+00 | 61.7%/61.6% | 99.6%/99.6% | 1580.3 (527%) | 46.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.468 | 368 | 7.44 | 4.00/4.00 | yes/yes | 0.00e+00/1.78e-17 | 0.00e+00/1.55e-13 | 60.1%/60.1% | 99.5%/99.5% | 296.4 (99%) | 20.2 | 0.0000 | 0.00 | yes/yes |
