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

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 1.732 | 19 | 0.30 | 31.57/100.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13e+00/2.13e+00 | 81.3%/82.0% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 1.732 | 434 | 0.57 | 3.57/4.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13e+00/2.13e+00 | 84.6%/84.6% | 100.0%/114.7% | 1063.4 (354%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| TOTG (default) + Ruckig | OK | 1.732 | 19 | 0.42 | 31.61/100.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13e+00/2.13e+00 | 81.3%/82.0% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched) + Ruckig | OK | 1.759 | 434 | 3.10 | 4.00/30.80 | yes/NO | 2.13e-03/1.46e-16 | 2.13e+00/2.13e+00 | 84.6%/84.6% | 100.0%/114.7% | 1063.4 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 1.732 | 434 | 2.33 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.13e+00/0.00e+00 | 84.4%/84.5% | 100.0%/100.0% | 1062.9 (354%) | 31.0 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.748 | 438 | 2.51 | 4.00/4.00 | yes/yes | 0.00e+00/9.35e-17 | 0.00e+00/2.03e-13 | 83.2%/83.3% | 99.6%/99.6% | 255.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col=0.005) | OK | 1.732 | 434 | 2.33 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.13e+00/0.00e+00 | 84.4%/84.5% | 100.0%/100.0% | 1062.9 (354%) | 31.0 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col=0.005) | OK | 1.748 | 438 | 2.55 | 4.00/4.00 | yes/yes | 0.00e+00/9.35e-17 | 0.00e+00/2.03e-13 | 83.2%/83.3% | 99.6%/99.6% | 255.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col+smooth=0.005) | OK | 1.732 | 434 | 2.34 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.13e+00/0.00e+00 | 84.4%/84.5% | 100.0%/100.0% | 1062.9 (354%) | 31.0 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col+smooth=0.005) | OK | 1.748 | 438 | 2.48 | 4.00/4.00 | yes/yes | 0.00e+00/9.35e-17 | 0.00e+00/2.03e-13 | 83.2%/83.3% | 99.6%/99.6% | 255.0 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5) (`plan6_ompl_scaled_05`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=0.5, acc=0.5
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 2.489 | 26 | 0.54 | 88.62/100.00 | yes/NO | 1.06e-03/1.44e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.6% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 2.489 | 624 | 0.88 | 0.62/4.00 | yes/NO | 1.06e-03/1.44e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/116.0% | 265.9 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| TOTG (default) + Ruckig | OK | 2.489 | 26 | 0.58 | 88.63/100.00 | yes/NO | 1.06e-03/1.44e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/100.6% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched) + Ruckig | OK | 2.502 | 624 | 4.08 | 4.00/14.23 | yes/NO | 1.06e-03/1.44e-17 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/116.0% | 265.9 (89%) | 8.2 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 2.492 | 624 | 3.12 | 4.00/4.00 | yes/yes | 0.00e+00/7.21e-15 | 1.06e+00/1.06e+00 | 99.9%/99.9% | 99.7%/99.7% | 213.6 (71%) | 6.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 2.508 | 628 | 3.25 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.06e-13 | 99.9%/99.9% | 99.8%/99.7% | 106.5 (35%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col=0.005) | OK | 2.492 | 624 | 3.13 | 4.00/4.00 | yes/yes | 0.00e+00/7.21e-15 | 1.06e+00/1.06e+00 | 99.9%/99.9% | 99.7%/99.7% | 213.6 (71%) | 6.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col=0.005) | OK | 2.508 | 628 | 3.21 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.06e-13 | 99.9%/99.9% | 99.8%/99.7% | 106.5 (35%) | 4.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col+smooth=0.005) | OK | 2.492 | 624 | 3.09 | 4.00/4.00 | yes/yes | 0.00e+00/7.21e-15 | 1.06e+00/1.06e+00 | 99.9%/99.9% | 99.7%/99.7% | 213.6 (71%) | 6.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col+smooth=0.005) | OK | 2.508 | 628 | 3.27 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/1.06e-13 | 99.9%/99.9% | 99.8%/99.7% | 106.5 (35%) | 4.8 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path (`plan4_cartesian_triangle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 4)`
- **Raw waypoints**: 77 | **Max raw chord dev**: 0.3879 rad
- **Cartesian fraction achieved**: 100.00%
- **Scaling factors**: vel=1, acc=1
- Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 2.318 | 25 | 2.02 | 17.88/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 2.318 | 581 | 2.08 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (default) + Ruckig | OK | 2.318 | 25 | 2.10 | 18.02/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (matched) + Ruckig | OK | 2.362 | 581 | 4.77 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 2.364 | 592 | 5.38 | 4.00/4.00 | yes/yes | 0.00e+00/5.17e-15 | 2.65e+00/3.39e+00 | 48.2%/48.3% | 100.0%/100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 2.528 | 633 | 20.12 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 41.8%/41.8% | 99.6%/99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 | yes/yes |
| vegam (TOPPRA, col=0.005) | OK | 2.248 | 563 | 3.95 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.54e+00/0.00e+00 | 49.0%/49.0% | 100.0%/100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 | yes/yes |
| vegam (TOPPRA3, col=0.005) | OK | 2.252 | 564 | 8.40 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 47.8%/47.8% | 99.9%/99.9% | 298.3 (99%) | 32.4 | 0.0081 | 4.39 | yes/yes |
| vegam (TOPPRA, col+smooth=0.005) | OK | 2.196 | 550 | 12.85 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.53e+00/0.00e+00 | 52.9%/52.9% | 99.7%/99.7% | 991.7 (331%) | 48.2 | 0.0094 | 5.88 | yes/yes |
| vegam (TOPPRA3, col+smooth=0.005) | OK | 2.332 | 584 | 29.02 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 52.9%/52.9% | 99.8%/99.7% | 297.5 (99%) | 37.4 | 0.0092 | 5.65 | yes/yes |

## OMPL RRTConnect Around Central Pillar (vegam_moveit Demo) (`ompl_pillar_avoidance`)

- **Source**: `vegam_moveit/demo/plan_demo.py (left -> right around pillar)`
- **Raw waypoints**: 39 | **Max raw chord dev**: 1.8566 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT [-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at (0.55, 0.0, 0.45)).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 3.509 | 37 | 1.35 | 8.77/100.00 | yes/NO | 3.54e-03/4.09e-16 | 3.54e+00/2.94e+00 | 95.0%/93.1% | 100.0%/100.4% | 70.8 (24%) | 10.7 | 0.0091 | 2.42 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 3.579 | 896 | 1.81 | 3.41/4.00 | yes/NO | 3.54e-03/4.09e-16 | 3.54e+00/2.94e+00 | 97.7%/97.8% | 100.0%/125.0% | 1769.0 (590%) | 58.2 | 0.0052 | 1.73 | yes/yes |
| TOTG (default) + Ruckig | OK | 3.509 | 37 | 1.54 | 9.18/100.00 | yes/NO | 3.54e-03/4.09e-16 | 3.54e+00/2.94e+00 | 95.0%/93.1% | 100.0%/100.4% | 70.8 (24%) | 10.7 | 0.0091 | 2.42 | yes/yes |
| TOTG (matched) + Ruckig | OK | 3.618 | 896 | 6.85 | 4.00/41.86 | yes/NO | 3.54e-03/4.09e-16 | 3.54e+00/2.94e+00 | 97.7%/97.8% | 100.0%/125.0% | 1769.0 (590%) | 57.9 | 0.0052 | 1.73 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 3.500 | 876 | 3.89 | 4.00/4.00 | yes/yes | 0.00e+00/2.56e-15 | 3.54e+00/2.94e+00 | 97.8%/97.8% | 100.0%/100.0% | 1723.9 (575%) | 41.1 | 0.0087 | 2.84 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 3.512 | 879 | 5.14 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 94.8%/94.8% | 99.9%/99.9% | 273.0 (91%) | 16.1 | 0.0086 | 2.85 | yes/yes |
| vegam (TOPPRA, col=0.005) | OK | 3.500 | 876 | 3.95 | 4.00/4.00 | yes/yes | 0.00e+00/2.56e-15 | 3.54e+00/2.94e+00 | 97.8%/97.8% | 100.0%/100.0% | 1723.9 (575%) | 41.1 | 0.0087 | 2.84 | yes/yes |
| vegam (TOPPRA3, col=0.005) | OK | 3.512 | 879 | 5.15 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 94.8%/94.8% | 99.9%/99.9% | 273.0 (91%) | 16.1 | 0.0086 | 2.85 | yes/yes |
| vegam (TOPPRA, col+smooth=0.005) | OK | 3.488 | 873 | 11.07 | 4.00/4.00 | yes/yes | 0.00e+00/4.61e-15 | 3.54e+00/2.94e+00 | 98.9%/98.9% | 99.9%/99.9% | 978.5 (326%) | 40.6 | 0.0094 | 2.64 | yes/yes |
| vegam (TOPPRA3, col+smooth=0.005) | OK | 3.484 | 872 | 19.09 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 97.4%/97.3% | 100.0%/99.9% | 298.4 (99%) | 22.8 | 0.0094 | 2.64 | yes/yes |

## 180-deg Joint Reversal (cf. MoveIt 2 #2600) (`issue2600_reversal`)

- **Source**: `Inspired by moveit/moveit2#2600`
- **Raw waypoints**: 11 | **Max raw chord dev**: 0.5000 rad
- **Scaling factors**: vel=1, acc=1
- 11-waypoint U-turn path on panda_joint1 (0.0 -> +0.5 -> 0.0 rad) with other joints held at 'ready'. Tests corner/reversal handling and acceleration limits.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (matched: tol=0.01, dt=0.004) | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (default) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| TOTG (matched) + Ruckig | FAIL: `TOTG computeTimeStamps returned false` | - | - | - | - | - | - | - | - | - | - | - | - | - | - |
| vegam (TOPPRA, 2nd-order) | OK | 1.452 | 364 | 2.67 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.464 | 367 | 2.71 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col=0.005) | OK | 1.452 | 364 | 2.67 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col=0.005) | OK | 1.464 | 367 | 2.69 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, col+smooth=0.005) | OK | 1.456 | 365 | 6.09 | 4.00/4.00 | yes/yes | 0.00e+00/3.62e-15 | 3.74e+00/3.74e+00 | 61.9%/61.9% | 99.7%/99.7% | 1869.1 (623%) | 52.8 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, col+smooth=0.005) | OK | 1.464 | 367 | 12.30 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.9%/60.9% | 99.9%/99.6% | 298.0 (99%) | 23.5 | 0.0000 | 0.00 | yes/yes |
