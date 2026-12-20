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
| TOTG (default: tol=0.1, dt=0.1) | OK | 1.731 | 19 | 0.31 | 30.54/100.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12e+00/2.12e+00 | 81.1%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 1.731 | 434 | 0.53 | 2.54/4.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.5% | 1062.0 (354%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| TOTG (default) + Ruckig | OK | 1.731 | 19 | 0.39 | 30.58/100.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12e+00/2.12e+00 | 81.1%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched) + Ruckig | OK | 1.758 | 434 | 2.83 | 4.00/30.02 | yes/NO | 2.12e-03/1.27e-16 | 2.12e+00/2.12e+00 | 84.4%/84.4% | 100.0%/114.5% | 1062.0 (354%) | 27.5 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 1.732 | 434 | 2.35 | 4.00/4.00 | yes/yes | 0.00e+00/1.20e-15 | 2.12e+00/2.12e+00 | 84.2%/84.3% | 99.8%/99.8% | 1060.2 (353%) | 27.7 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.744 | 437 | 2.46 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 83.2%/83.2% | 99.9%/99.9% | 256.1 (85%) | 14.3 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 6: Scaled (vel=0.5, acc=0.5) (`plan6_ompl_scaled_05`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 6)`
- **Raw waypoints**: 14 | **Max raw chord dev**: 0.0000 rad
- **Scaling factors**: vel=0.5, acc=0.5
- Panda arm starting at 'ready', avoiding cuboid box1 (0.1 x 1.5 x 0.5 m at (0.48, 0.0, 0.25)) to reach pose (0.7, 0.0, 0.59), quat (x=-1, y=0, z=0, w=0).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 2.486 | 26 | 0.54 | 86.29/100.00 | yes/NO | 1.06e-03/1.72e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/101.0% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 2.486 | 623 | 0.86 | 2.29/4.00 | yes/NO | 1.06e-03/1.72e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/124.1% | 265.5 (89%) | 7.9 | 0.0000 | 0.00 | yes/yes |
| TOTG (default) + Ruckig | OK | 2.486 | 26 | 0.65 | 86.29/100.00 | yes/NO | 1.06e-03/1.72e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/101.0% | 10.6 (4%) | 1.6 | 0.0000 | 0.00 | yes/yes |
| TOTG (matched) + Ruckig | OK | 2.500 | 623 | 4.01 | 4.00/15.72 | yes/NO | 1.06e-03/1.72e-16 | 1.06e+00/1.06e+00 | 100.0%/100.0% | 100.0%/124.1% | 265.5 (89%) | 7.9 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 2.488 | 623 | 3.15 | 4.00/4.00 | yes/yes | 0.00e+00/9.66e-16 | 1.06e+00/1.06e+00 | 99.9%/99.9% | 99.9%/99.9% | 259.6 (87%) | 8.0 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 2.504 | 627 | 3.17 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/4.76e-14 | 99.9%/99.9% | 99.9%/99.9% | 106.6 (36%) | 4.8 | 0.0000 | 0.00 | yes/yes |

## MoveIt 2 Tutorial Plan 4: Cartesian Triangle Path (`plan4_cartesian_triangle`)

- **Source**: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp (Plan 4)`
- **Raw waypoints**: 77 | **Max raw chord dev**: 0.3879 rad
- **Cartesian fraction achieved**: 100.00%
- **Scaling factors**: vel=1, acc=1
- Cartesian triangle starting at (0.55, -0.05, 0.8), quat (w=1.0), stepping down 0.2 m, right 0.2 m, and diagonally back up/left/back with eef_step=0.01 m.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 2.318 | 25 | 1.66 | 17.88/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 2.318 | 581 | 2.07 | 1.88/4.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 72.3 | 0.0020 | 1.34 | yes/yes |
| TOTG (default) + Ruckig | OK | 2.318 | 25 | 1.79 | 18.02/100.00 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/52.5% | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 | yes/yes |
| TOTG (matched) + Ruckig | OK | 2.362 | 581 | 4.72 | 4.00/46.08 | yes/NO | 2.65e-03/1.02e-16 | 2.65e+00/3.39e+00 | 53.8%/53.8% | 100.4%/119.2% | 1313.2 (438%) | 71.7 | 0.0020 | 1.34 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 2.364 | 592 | 5.35 | 4.00/4.00 | yes/yes | 0.00e+00/5.17e-15 | 2.65e+00/3.39e+00 | 48.2%/48.3% | 100.0%/100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 2.528 | 633 | 20.19 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 41.8%/41.8% | 99.6%/99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 | yes/yes |

## OMPL RRTConnect Around Central Pillar (vegam_moveit Demo) (`ompl_pillar_avoidance`)

- **Source**: `vegam_moveit/demo/plan_demo.py (left -> right around pillar)`
- **Raw waypoints**: 111 | **Max raw chord dev**: 3.5683 rad
- **Scaling factors**: vel=1, acc=1
- Panda arm swinging from LEFT [1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] to RIGHT [-1.35, 0.35, 0, -1.75, 0, 2.1, 0.785] around a central pillar (0.12 x 0.12 x 0.9 m at (0.55, 0.0, 0.45)).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End |v| (rad/s) | Start/End |a| (rad/s^2) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s^3) | RMS Jerk fd (rad/s^3) | Joint Dev (rad) | EEF Dev (mm) | Scene Valid (wp/dense col) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 6.536 | 67 | 6.83 | 35.57/100.00 | yes/NO | 2.86e-03/1.56e-15 | 2.86e+00/3.61e+00 | 100.0%/100.0% | 100.0%/100.7% | 41.6 (14%) | 8.2 | 0.0110 | 6.49 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 6.543 | 1637 | 8.45 | 2.99/4.00 | yes/NO | 2.86e-03/1.56e-15 | 2.86e+00/3.61e+00 | 100.0%/100.0% | 100.0%/117.5% | 1286.1 (429%) | 43.1 | 0.0029 | 1.74 | yes/yes |
| TOTG (default) + Ruckig | OK | 6.536 | 67 | 7.33 | 35.60/100.00 | yes/NO | 2.86e-03/1.56e-15 | 2.86e+00/3.61e+00 | 100.0%/100.0% | 100.0%/100.7% | 41.6 (14%) | 8.2 | 0.0110 | 6.49 | yes/yes |
| TOTG (matched) + Ruckig | OK | 6.592 | 1637 | 21.54 | 4.00/49.81 | NO/NO | 2.86e-03/1.56e-15 | 2.86e+00/3.61e+00 | 100.0%/100.0% | 4287.1%/6704.5% | 37756.1 (12585%) | 675.4 | 0.0029 | 1.74 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 6.492 | 1624 | 8.41 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 2.85e+00/0.00e+00 | 100.0%/100.0% | 99.9%/99.9% | 900.9 (300%) | 30.4 | 0.0041 | 2.52 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 6.512 | 1629 | 9.55 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/6.36e-13 | 100.0%/100.0% | 100.0%/100.0% | 235.8 (79%) | 9.6 | 0.0042 | 2.47 | yes/yes |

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
| vegam (TOPPRA, 2nd-order) | OK | 1.452 | 364 | 2.59 | 4.00/4.00 | yes/yes | 0.00e+00/1.00e-15 | 3.73e+00/3.73e+00 | 61.8%/61.9% | 99.6%/99.6% | 1789.4 (596%) | 50.3 | 0.0000 | 0.00 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.464 | 367 | 2.52 | 4.00/4.00 | yes/yes | 0.00e+00/0.00e+00 | 0.00e+00/0.00e+00 | 60.2%/60.2% | 99.9%/99.8% | 291.1 (97%) | 20.4 | 0.0000 | 0.00 | yes/yes |
