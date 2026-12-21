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
| TOTG (tol=0.1, dt=0.1) | OK | 1.729 | 19 | 0.32 | 28.79/100.00 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 80.8%/81.7% | 100.0%/100.4% | 42.5 (14%) | 5.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 1.729 | 434 | 0.57 | 0.79/4.00 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 84.4%/84.2% | 100.0%/110.9% | 1061.6 (354%) | 27.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 1.729 | 19 | 0.41 | 28.86/100.00 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 80.8%/81.7% | 100.0%/100.4% | 42.5 (14%) | 5.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 1.756 | 434 | 2.97 | 4.00/28.35 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 84.4%/84.2% | 100.0%/110.9% | 1061.6 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.732 | 434 | 2.38 | 4.00/4.00 | yes/yes | 0.00e+00/2.87e-15 | 2.12e+00/2.12e+00 | 84.0%/84.1% | 99.6%/99.6% | 1057.7 (353%) | 27.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.744 | 437 | 2.52 | 4.00/4.00 | yes/yes | 0.00e+00/1.26e-18 | 0.00e+00/7.10e-14 | 83.0%/83.0% | 99.7%/99.7% | 255.4 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.744 | 437 | 2.46 | 4.00/4.00 | yes/yes | 0.00e+00/1.26e-18 | 0.00e+00/7.10e-14 | 83.0%/83.0% | 99.7%/99.7% | 255.4 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 1.729 | 434 | 0.54 | 0.79/4.00 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 84.4%/84.2% | 100.0%/110.9% | 1061.6 (354%) | 27.8 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 1.756 | 434 | 2.99 | 4.00/28.35 | yes/NO | 2.12e-03/2.17e-16 | 2.12e+00/2.12e+00 | 84.4%/84.2% | 100.0%/110.9% | 1061.6 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.732 | 434 | 2.41 | 4.00/4.00 | yes/yes | 0.00e+00/2.87e-15 | 2.12e+00/2.12e+00 | 84.0%/84.1% | 99.6%/99.6% | 1057.7 (353%) | 27.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.744 | 437 | 2.48 | 4.00/4.00 | yes/yes | 0.00e+00/1.26e-18 | 0.00e+00/7.10e-14 | 83.0%/83.0% | 99.7%/99.7% | 255.4 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.732 | 434 | 2.35 | 4.00/4.00 | yes/yes | 0.00e+00/2.87e-15 | 2.12e+00/2.12e+00 | 84.0%/84.1% | 99.6%/99.6% | 1057.7 (353%) | 27.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.744 | 437 | 2.48 | 4.00/4.00 | yes/yes | 0.00e+00/1.26e-18 | 0.00e+00/7.10e-14 | 83.0%/83.0% | 99.7%/99.7% | 255.4 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.732 | 434 | 2.40 | 4.00/4.00 | yes/yes | 0.00e+00/2.87e-15 | 2.12e+00/2.12e+00 | 84.0%/84.1% | 99.6%/99.6% | 1057.7 (353%) | 27.6 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.744 | 437 | 2.50 | 4.00/4.00 | yes/yes | 0.00e+00/1.26e-18 | 0.00e+00/7.10e-14 | 83.0%/83.0% | 99.7%/99.7% | 255.4 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5) (`plan6_ompl_scaled_05`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=0.5, acc=0.5
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.483 | 26 | 0.54 | 83.18/100.00 | yes/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.5% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.483 | 622 | 0.92 | 3.18/4.00 | yes/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/112.0% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.483 | 26 | 0.66 | 83.18/100.00 | yes/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.5% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.484 | 622 | 4.44 | 3.24/4.40 | NO/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 2145.2%/2225.0% | 5428.0 (1809%) | 167.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 2.484 | 622 | 3.13 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 99.9%/99.9% | 218.1 (73%) | 6.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 2.500 | 626 | 3.23 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 100.0%/99.9% | 106.8 (36%) | 4.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 2.500 | 626 | 3.20 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 100.0%/99.9% | 106.8 (36%) | 4.9 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.483 | 622 | 0.86 | 3.18/4.00 | yes/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/112.0% | 265.4 (88%) | 7.1 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.484 | 622 | 4.38 | 3.24/4.40 | NO/NO | 1.06e-03/1.27e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 2145.2%/2225.0% | 5428.0 (1809%) | 167.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.484 | 622 | 3.14 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 99.9%/99.9% | 218.1 (73%) | 6.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.500 | 626 | 3.21 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 100.0%/99.9% | 106.8 (36%) | 4.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.484 | 622 | 3.13 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 99.9%/99.9% | 218.1 (73%) | 6.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.500 | 626 | 3.23 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 100.0%/99.9% | 106.8 (36%) | 4.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.484 | 622 | 3.13 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 99.9%/99.9% | 218.1 (73%) | 6.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.500 | 626 | 3.21 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 100.0%/99.9% | 106.8 (36%) | 4.9 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path (`plan4_cartesian_triangle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 4)`
- **Raw waypoints**: 77 | **Max raw chord dev**: 0.3879 rad
- **Cartesian fraction achieved**: 100.00%
- **Scaling factors**: vel=1, acc=1
- Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.318 | 25 | 2.15 | 17.88/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.318 | 581 | 2.69 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.318 | 25 | 2.32 | 18.02/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.42 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.964 | 492 | 3.85 | 4.00/4.00 | yes/yes | 0.00e+00/1.05e-15 | 2.23e+00/3.74e+00 | 49.2%/49.1% | 99.6%/99.6% | 2086.9 (696%) | 65.0 | 0.0516 | 25.98 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.976 | 495 | 4.53 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 48.6%/48.6% | 99.7%/99.7% | 288.8 (96%) | 28.4 | 0.0516 | 26.13 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.672 | 419 | 14.35 | 4.00/4.00 | yes/yes | 0.00e+00/1.51e-18 | 0.00e+00/1.13e-13 | 55.7%/55.7% | 99.7%/99.7% | 297.5 (99%) | 31.4 | 0.0954 | 44.46 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.318 | 581 | 2.69 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 2.362 | 581 | 5.35 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.364 | 592 | 5.38 | 4.00/4.00 | yes/yes | 0.00e+00/5.17e-15 | 2.65e+00/3.39e+00 | 48.2%/48.3% | 100.0%/100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 2.528 | 633 | 20.14 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 41.8%/41.8% | 99.6%/99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.248 | 563 | 4.02 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.54e+00/0.00e+00 | 49.0%/49.0% | 100.0%/100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 2.252 | 564 | 8.55 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 47.8%/47.8% | 99.9%/99.9% | 298.3 (99%) | 32.4 | 0.0081 | 4.39 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 2.196 | 550 | 13.57 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.53e+00/0.00e+00 | 52.9%/52.9% | 99.7%/99.7% | 991.7 (331%) | 48.2 | 0.0094 | 5.88 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 2.332 | 584 | 29.71 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 52.9%/52.9% | 99.8%/99.7% | 297.5 (99%) | 37.4 | 0.0092 | 5.65 | yes/yes |

## OMPL RRTConnect Around Central Pillar (vegam_moveit Demo) (`ompl_pillar_avoidance`)

- **Source**: `vegam_moveit/demo/plan_demo.py (left -> right around pillar)`
- **Raw waypoints**: 36 | **Max raw chord dev**: 1.2213 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT [-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at (0.55, 0.0, 0.45)).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (tol=0.1, dt=0.1) | OK | 2.980 | 31 | 1.26 | 79.86/100.00 | yes/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.0%/100.8% | 43.6 (15%) | 8.5 | 0.0088 | 0.67 | yes/yes |
| TOTG (tol=0.1, dt=0.004) | OK | 2.980 | 746 | 1.74 | 3.86/4.00 | yes/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.3%/118.9% | 1450.9 (484%) | 45.3 | 0.0168 | 1.09 | yes/yes |
| TOTG (tol=0.1, dt=0.1) + Ruckig | OK | 2.980 | 31 | 1.32 | 79.89/100.00 | yes/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.0%/100.8% | 43.6 (15%) | 8.5 | 0.0088 | 0.67 | yes/yes |
| TOTG (tol=0.1, dt=0.004) + Ruckig | OK | 3.022 | 746 | 6.32 | 4.00/45.77 | NO/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 1462.5%/1462.5% | 11045.7 (3682%) | 331.7 | 0.0168 | 1.09 | yes/yes |
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 2.884 | 722 | 3.84 | 4.00/4.00 | yes/yes | 0.00e+00/7.94e-16 | 2.18e+00/3.24e+00 | 99.9%/99.9% | 99.9%/99.9% | 790.9 (264%) | 30.3 | 0.0738 | 11.54 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 2.896 | 725 | 3.89 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 100.0%/100.0% | 99.9%/99.9% | 270.6 (90%) | 15.0 | 0.0738 | 11.47 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 2.880 | 721 | 15.14 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.99e-13 | 96.5%/96.5% | 99.9%/99.8% | 298.2 (99%) | 18.5 | 0.0738 | 33.57 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | OK | 2.999 | 751 | 1.63 | 3.33/4.00 | yes/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.0%/118.9% | 1433.1 (478%) | 45.1 | 0.0043 | 0.19 | yes/yes |
| TOTG (tol=0.01, dt=0.004) + Ruckig | OK | 3.042 | 751 | 6.23 | 4.00/45.94 | NO/NO | 2.18e-03/6.55e-16 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 1462.5%/1462.5% | 11045.7 (3682%) | 330.6 | 0.0043 | 0.19 | yes/yes |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 2.996 | 750 | 4.05 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.0%/100.0% | 702.0 (234%) | 28.0 | 0.0075 | 0.37 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 3.016 | 755 | 4.27 | 4.00/4.00 | yes/yes | 0.00e+00/5.49e-17 | 0.00e+00/1.87e-13 | 99.9%/99.9% | 99.8%/99.8% | 270.3 (90%) | 13.5 | 0.0074 | 0.36 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 2.996 | 750 | 4.03 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.18e+00/3.24e+00 | 100.0%/100.0% | 100.0%/100.0% | 702.0 (234%) | 28.0 | 0.0075 | 0.37 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 3.016 | 755 | 4.28 | 4.00/4.00 | yes/yes | 0.00e+00/5.49e-17 | 0.00e+00/1.87e-13 | 99.9%/99.9% | 99.8%/99.8% | 270.3 (90%) | 13.5 | 0.0074 | 0.36 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 3.012 | 754 | 11.11 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.17e+00/0.00e+00 | 99.6%/99.6% | 99.8%/99.8% | 1415.4 (472%) | 43.9 | 0.0088 | 4.52 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 3.012 | 754 | 16.97 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/2.88e-12 | 99.9%/99.9% | 99.8%/99.7% | 297.7 (99%) | 19.7 | 0.0090 | 4.52 | yes/yes |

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
| vegam TOPPRA (tol=0.1, col=0.05) | OK | 1.312 | 329 | 2.62 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 3.73e+00/0.00e+00 | 55.5%/55.5% | 99.4%/99.4% | 1621.5 (541%) | 51.9 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, col=0.05) | OK | 1.324 | 332 | 3.01 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 54.2%/54.2% | 99.9%/99.9% | 298.1 (99%) | 21.5 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.1, smooth=0.05) | OK | 1.324 | 332 | 10.90 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 54.9%/54.9% | 99.4%/99.3% | 297.6 (99%) | 25.0 | 0.0000 | 0.00 | yes/yes |
| TOTG (tol=0.01, dt=0.004) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (tol=0.01, dt=0.004) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| vegam TOPPRA (tol=0.01, col=1e-6) | OK | 1.452 | 364 | 2.66 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=1e-6) | OK | 1.464 | 367 | 2.70 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, col=0.005) | OK | 1.452 | 364 | 2.67 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, col=0.005) | OK | 1.464 | 367 | 2.69 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA (tol=0.01, smooth=0.005) | OK | 1.456 | 365 | 6.75 | 4.00/4.00 | yes/yes | 0.00e+00/3.62e-15 | 3.74e+00/3.74e+00 | 61.9%/61.9% | 99.7%/99.7% | 1869.1 (623%) | 52.8 | 0.0000 | 0.00 | yes/yes |
| vegam TOPPRA3 (tol=0.01, smooth=0.005) | OK | 1.464 | 367 | 12.98 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.9%/60.9% | 99.9%/99.6% | 298.0 (99%) | 23.5 | 0.0000 | 0.00 | yes/yes |
