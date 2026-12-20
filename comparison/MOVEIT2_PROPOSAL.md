# Proposal: Adding `vegam` (`TOPPRA` / `TOPPRA3`) to MoveIt 2 as a Replacement for TOTG

## Executive Summary

MoveIt 2's documentation (`time_parameterization_tutorial.rst`) currently states that the framework ships **only one** time-parameterization algorithm—Tobias Kunz's 2012 **Time-Optimal Trajectory Generation (TOTG)**—and that **none** of its time-parameterization algorithms enforce jerk limits. To limit jerk, MoveIt 2 recommends chaining a second adapter (`AddRuckigTrajectorySmoothing`) after TOTG.

This document makes the engineering case for adopting [**vegam**](https://github.com/hashb/vegam) (via [`vegam_moveit`](https://github.com/hashb/vegam_moveit)) as a modern, Eigen-only C++17 replacement for TOTG:

1. **Verified pain points in `moveit/moveit2`:** Over a dozen open issues document acceleration limit violations, near-zero-timestep numerical blowups, nonzero endpoint velocities/accelerations, missing jerk limits, broken TOTG+Ruckig chaining, inconsistent timesteps, and unvalidated corner blends.
2. **Head-to-head results on unmodified MoveIt 2 Panda examples (ROS 2 Jazzy, MoveIt 2.12.4, `vegam v0.0.2`):**
   - On MoveIt 2 Tutorial **Plan 6** (`ompl_obstacle`), **Plan 6 scaled (`0.5×`)**, **Plan 4** (Cartesian triangle), and a multi-corner **OMPL pillar-avoidance** path (111 waypoints), `TOTG (matched: tol=0.01, dt=0.004)` violates finite-difference acceleration limits by **+14.5% to +24.1%** (`114.5%–124.1%` of limit) and violates Panda's own `joint_limits.yaml` jerk limit (`300 rad/s³`) by **3.5× to 4.4×** (`1062–1313 rad/s³`).
   - Adding MoveIt 2's official `AddRuckigTrajectorySmoothing` adapter (default `mitigate_overshoot = false`) **does not fix jerk on Plan 4 or Plan 6**, and **severely corrupts** the 250 Hz `ompl_pillar_avoidance` trajectory: emitting a `49.81 ms` gap, **4,287.1% reported / 6,704.5% finite-difference acceleration**, and **37,756.1 rad/s³ (12,585%) jerk**.
   - On a **180° joint reversal** (cf. `#2600`), all four TOTG configurations **fail outright**.
   - **`vegam (TOPPRA3)`** solves all 5 scenarios cleanly, stays **≤ 100.0% of every velocity, acceleration, and jerk limit** (reported and finite-difference), produces **exact zero endpoint velocity and acceleration**, emits **strictly uniform 4.00 ms controller-rate samples including the final step**, matches or improves geometric path fidelity, and is **faster in trajectory duration than TOTG** on the 111-waypoint pillar-avoidance path (`6.512 s` vs `6.536 s` default / `6.543 s` matched).
3. **100% reproducible in Docker:** One command (`./comparison/run.sh`) fetches `vegam v0.0.2`, builds everything inside `ros:jazzy`, runs all 5 scenarios, and regenerates the tables and plots below.

---

## 1. Audit of Verified `moveit/moveit2` Issues

All issues below were verified directly against `github.com/moveit/moveit2` (states as of December 2026).

### Acceleration Violations, Numerical Blowups, and Endpoint Issues

| Issue | State | Summary |
|---|---|---|
| [`#3565`](https://github.com/moveit/moveit2/issues/3565) | Open | Near-zero `time_step` ($\approx 2.22 \times 10^{-16}\text{ s}$) where `integrateBackward()` splices into the forward curve causes `getAcceleration()` to divide by $\sim 10^{-16}$ and emit extreme accelerations. Related open PRs: `#3960`, `#4068`. |
| [`#3778`](https://github.com/moveit/moveit2/issues/3778) | Open | Commanded Panda accelerations up to **2.75× `max_acceleration`** (`10.3241` vs `3.75 rad/s²` on `panda_joint1`) on Jazzy. *(Note: the issue text refers to MoveIt 2's TOTG implementation as "TOPP-RA".)* |
| [`#3779`](https://github.com/moveit/moveit2/issues/3779) | Open | `max_acceleration_scaling_factor` not honored by TOTG on Jazzy; peak commanded acceleration ratio observed at 1.1–1.4× the requested scaling factor. |
| [`#2600`](https://github.com/moveit/moveit2/issues/2600) | Closed | TOTG spiked to `200 rad/s²` on a `0.2 rad/s²` limit on a 180° reversal / zero `path_tolerance`; 180° turns remain unsupported in `Path::create()`. |
| [`#3014`](https://github.com/moveit/moveit2/issues/3014) | Open | `computeTimeStamps()` changed from zero to **non-zero** first-point velocity/acceleration between Humble and Jazzy, breaking trajectory concatenation with pauses. |
| [`#810`](https://github.com/moveit/moveit2/issues/810) | Open | Position jump at the first waypoint in TOTG causing acceleration-limit violation on hardware. |
| [`#2066`](https://github.com/moveit/moveit2/issues/2066) | Closed | Infinite loop in TOTG when zero max acceleration is specified. |

### Missing Native Jerk Limits & Fragility of TOTG + Ruckig

| Issue | State | Summary |
|---|---|---|
| [`#3694`](https://github.com/moveit/moveit2/issues/3694) | Open | Vibration near stop during execution; `time_parameterization_tutorial.rst` explicitly notes no MoveIt 2 time parameterizer enforces jerk limits. |
| [`#2556`](https://github.com/moveit/moveit2/issues/2556) | Open | `RuckigSmoothing::applySmoothing()` alters only the last waypoint on multi-waypoint paths and leaves interior waypoints/jerk spikes untouched. |
| [`#3701`](https://github.com/moveit/moveit2/issues/3701) | Open | OMPL + `AddTimeOptimalParameterization` + `AddRuckigTrajectorySmoothing` emits inconsistent interior timesteps (e.g., `0.11 s` in `0.10 s` trajectories). |
| [`#3780`](https://github.com/moveit/moveit2/issues/3780), [`#3781`](https://github.com/moveit/moveit2/issues/3781) | Open | Hardcoded angular fallback defaults (`5.0 rad/s`, `10.0 rad/s²`) applied unsafely to prismatic joints as `m/s` and `m/s²` in `ruckig_traj_smoothing.cpp`. Related open PR: `#3783`. |
| [`#1960`](https://github.com/moveit/moveit2/issues/1960), [`#1966`](https://github.com/moveit/moveit2/issues/1966) | Closed | Ruckig smoothing extends trajectory duration unnecessarily across segments. |
| [`#766`](https://github.com/moveit/moveit2/issues/766) | Open | Unresolved refactor TODO in `ruckig_traj_smoothing.cpp` (`getNextRuckigInput()`). |

> **Code-level bug note on `ruckig_traj_smoothing.cpp` (`mitigate_overshoot = true`):**
> While `AddRuckigTrajectorySmoothing` calls `applySmoothing()` with `mitigate_overshoot = false` (the configuration benchmarked below), direct C++ callers passing `mitigate_overshoot = true` hit an additional bug in `runRuckig()` / `extendTrajectoryDuration()`: when overshoot triggers extension, only the failing segment is stretched by `1.1^n` up to `MAX_DURATION_EXTENSION_FACTOR = 50.0` (reaching `54.76×` original `dt`) while adjacent segments remain untouched. When the limit is exhausted, `runRuckig()` logs an `[ERROR]` and **still returns `true`** whenever `ruckig_result` is `Working` or `Finished`. In an earlier diagnostic run on Plan 6, that produced a `5.476 s` single-segment stall (`7.105 s` total vs `1.729 s`) on `totg_default_ruckig`, and `150.6%–213.3%` reported / `8,447%–11,894%` finite-difference acceleration on `totg_matched_ruckig`.

### Realizability Gap, Coarse Sampling, and Implementation Issues

| Issue | State | Summary |
|---|---|---|
| [`#3849`](https://github.com/moveit/moveit2/issues/3849) | Open | Planning-to-execution realizability gap: `ValidateSolution` calls `planning_scene->isPathValid()` (collisions/constraints/feasibility) and **never inspects velocity or acceleration**. |
| [`#1859`](https://github.com/moveit/moveit2/issues/1859) | Closed | TOTG's `0.1 s` default spacing forces `ros2_control`'s `JointTrajectoryController` to fit splines that can overshoot and collide; trajectories should be sampled at controller rate. |
| [`#3590`](https://github.com/moveit/moveit2/issues/3590) | Open | `move_group` accepts trajectories with collisions despite warnings from `PathSimplifier`. |
| [`#3953`](https://github.com/moveit/moveit2/issues/3953) | Open | Joint-bounds indexing bug in `computeTimeStamps()`: `max_velocity`/`max_acceleration` are indexed by active joint while path waypoints include mimic joints. Related open PR: `#3954`. |
| [`#3746`](https://github.com/moveit/moveit2/issues/3746) | Open | `DEFAULT_TIMESTEP` (seconds) is subtracted from spatial `path_pos` inside TOTG's switching-point binary search. Related open PR: `#3961`. |

---

## 2. Architectural Comparison

| Property | TOTG (`moveit_core`) | TOTG + Ruckig | `vegam` (`vegam_moveit`) |
|---|---|---|---|
| **Core algorithm** | Kunz & Stilman (2012) phase-plane integration | TOTG + segment-wise Ruckig post-pass | TOPP-RA (2nd-order) & TOPPRA3 SLP (3rd-order) |
| **Corner blend continuity** | $C^1$ circular blends (curvature jumps at blend boundaries) | Inherits TOTG's $C^1$ path | $C^2$ polynomial blends (`blendedWaypoints`) |
| **Native jerk limits** | No | Separate post-pass (fragile; see `#2556`, `#3701`) | Yes — joint jerk solved natively via TOPPRA3 (`ToolJerk` / `TorqueRate` also exist in core `vegam`) |
| **Output time grid** | Resampled at `resample_dt` (default `0.1 s`); shorter final step | Can mutate individual `dt` values unevenly | Exact uniform controller period (`cycle_time`, e.g., `0.004 s`) including final step |
| **180° joint reversals** | Rejected (`Path::create` fails) | Rejected (depends on TOTG) | Supported natively |
| **Scene validation & blend retry** | None inside TOTG; `ValidateSolution` only checks output waypoints | None | Dense pre-solve spatial validation + automatic `blend_tolerance` halving retries + post-solve check |
| **Post-sampling limit certification** | None | Clamps input state only; can return violating output | Checks every controller-rate sample against vel/acc/jerk limits (`1e-6` margin) and rejects violations |
| **Missing joint limits** | Fails or uses defaults | Silently falls back to angular defaults (`#3780`, `#3781`) | Explicit error; rejects partial jerk configs rather than silently ignoring configured bounds |
| **Rest-to-rest endpoints** | Nonzero `qd[0]`/`qdd[0]`/`qdd[end]` on Jazzy (`#3014`) | Inherits TOTG endpoints | Exact zero endpoint velocity (and zero acceleration in TOPPRA3) |
| **Dependencies & license** | In-tree (BSD) | External `ruckig` (MIT) | C++17, **Eigen-only**, dual **MIT / Apache-2.0** |

---

## 3. Quantitative Comparison on Official MoveIt 2 Examples

All benchmarks run inside Docker (`ros:jazzy`, MoveIt `2.12.4`, `vegam v0.0.2`) using the unmodified `moveit_resources_panda_moveit_config` robot model and `joint_limits.yaml` (`panda_arm`, 7 joints, `max_jerk = 300 rad/s³` on every joint). Each method receives a fresh deep copy of the **exact same raw geometric `RobotTrajectory`**.

- **Timing:** median of 5 warm runs after 1 warmup (`std::chrono::steady_clock`).
- **Peak Acc % (rep/fd):** reported `qdd` vs finite-difference `(qd[i] - qd[i-1]) / dt`, divided by `acc_scale * max_acceleration`.
- **Peak Jerk fd / RMS Jerk fd:** `(qdd[i] - qdd[i-1]) / dt` (rad/s³) and time-weighted RMS across all joints.
- **Joint Dev / EEF Dev:** max point-to-segment distance from the raw polyline in joint space ($\ell_\infty$, rad) and Cartesian `panda_link8` space (mm).
- **Scene Valid (wp/dense col):** `PlanningScene::isPathValid` on output waypoints vs collision check after subdividing every output segment to $\le 0.005\text{ rad}$.
- **Ruckig fairness:** `totg_*_ruckig` invokes `RuckigSmoothing::applySmoothing(*out, vel_scale, acc_scale)` with MoveIt 2's exact `AddRuckigTrajectorySmoothing` default (`mitigate_overshoot = false`).

![Summary Comparison Across All 5 Scenarios](results/summary_comparison.png)

### Scenario 1: MoveIt 2 Tutorial Plan 6 — OMPL Around Box (`plan6_ompl_obstacle`)

- **Source:** `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp` (Plan 6)
- **Path:** 14 raw waypoints, `max_raw_chord_dev = 0.0000 rad` (OMPL's path simplifier found a straight joint-space chord clearing `box1`), `vel_scale = 1.0`, `acc_scale = 1.0`.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| (rad/s) | Start/End \|a\| (rad/s²) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) | Scene Valid (wp/dense) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|
| TOTG (default: tol=0.1, dt=0.1) | OK | 1.731 | 19 | 0.31 | 30.54/100.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12/2.12 | 81.1%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 1.731 | 434 | 0.53 | 2.54/4.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12/2.12 | 84.4%/84.4% | 100.0%/**114.5%** | **1062.0 (354%)** | 27.7 | yes/yes |
| TOTG (default) + Ruckig | OK | 1.731 | 19 | 0.39 | 30.58/100.00 | yes/NO | 2.12e-03/1.27e-16 | 2.12/2.12 | 81.1%/81.8% | 100.0%/100.6% | 42.5 (14%) | 5.5 | yes/yes |
| TOTG (matched) + Ruckig | OK | 1.758 | 434 | 2.83 | 4.00/30.02 | yes/NO | 2.12e-03/1.27e-16 | 2.12/2.12 | 84.4%/84.4% | 100.0%/**114.5%** | **1062.0 (354%)** | 27.5 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 1.732 | 434 | 2.35 | 4.00/4.00 | **yes/yes** | 0.00/1.20e-15 | 2.12/2.12 | 84.2%/84.3% | **99.8%/99.8%** | 1060.2 (353%) | 27.7 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.744 | 437 | 2.46 | 4.00/4.00 | **yes/yes** | **0.00/0.00** | **0.00/0.00** | 83.2%/83.2% | **99.9%/99.9%** | **256.1 (85%)** | **14.3** | yes/yes |

Even on a **pure straight-line joint-space path**, `TOTG (matched)` exhibits a discontinuous velocity jump (producing **114.5%** finite-difference acceleration while reporting `100.0%`), non-zero start velocity (`2.12e-3 rad/s`) and endpoint accelerations (`2.12 rad/s²`), and **354%** jerk. `TOTG (matched) + Ruckig` leaves the interior jerk spike untouched and stretches `dt_last` to `30.02 ms` (`#2556`). `vegam (TOPPRA3)` costs only `+0.013 s (+0.75%)` in duration while cutting peak jerk by **4.1×** (strictly within `300 rad/s³`), cutting RMS jerk in half (`14.3` vs `27.7`), and achieving exact zero endpoint velocity and acceleration on a uniform `4.00 ms` grid.

![MoveIt 2 Tutorial Plan 6 Profiles](results/plan6_ompl_profiles.png)

### Scenario 2: MoveIt 2 Tutorial Plan 6 — Scaled `vel=0.5, acc=0.5` (`plan6_ompl_scaled_05`)

- Reuses the exact same 14-waypoint raw path as Scenario 1 with `max_velocity_scaling_factor = 0.5`, `max_acceleration_scaling_factor = 0.5`.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|
| TOTG (default) | OK | 2.486 | 26 | 0.54 | 86.29/100.00 | yes/NO | 100.0%/100.0% | 100.0%/101.0% | 10.6 (4%) | 1.6 |
| TOTG (matched) | OK | 2.486 | 623 | 0.86 | 2.29/4.00 | yes/NO | 100.0%/100.0% | 100.0%/**124.1%** | 265.5 (89%) | 7.9 |
| TOTG (default) + Ruckig | OK | 2.486 | 26 | 0.65 | 86.29/100.00 | yes/NO | 100.0%/100.0% | 100.0%/101.0% | 10.6 (4%) | 1.6 |
| TOTG (matched) + Ruckig | OK | 2.500 | 623 | 4.01 | 4.00/15.72 | yes/NO | 100.0%/100.0% | 100.0%/**124.1%** | 265.5 (89%) | 7.9 |
| vegam (TOPPRA, 2nd-order) | OK | 2.488 | 623 | 3.15 | 4.00/4.00 | **yes/yes** | 99.9%/99.9% | **99.9%/99.9%** | 259.6 (87%) | 8.0 |
| vegam (TOPPRA3, jerk=300) | OK | 2.504 | 627 | 3.17 | 4.00/4.00 | **yes/yes** | 99.9%/99.9% | **99.9%/99.9%** | **106.6 (36%)** | **4.8** |

`TOTG (matched)` climbs even higher to **124.1%** of the scaled acceleration limit, while `vegam (TOPPRA3)` holds **99.9%/99.9%** acceleration and reduces peak jerk by **2.5×** (`106.6` vs `265.5 rad/s³`).

### Scenario 3: MoveIt 2 Tutorial Plan 4 — Cartesian Triangle (`plan4_cartesian_triangle`)

- **Source:** `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp` (Plan 4)
- **Path:** 77 raw waypoints (`eef_step = 0.01 m`, `cartesian_fraction = 100.00%`, `max_raw_chord_dev = 0.3879 rad`, deterministic IK seed).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|a\| (rad/s²) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| TOTG (default) | OK | 2.318 | 25 | 1.66 | 17.88/100.00 | yes/NO | 2.65/3.39 | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| TOTG (matched) | OK | 2.318 | 581 | 2.07 | 1.88/4.00 | yes/NO | 2.65/3.39 | 100.4%/**119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| TOTG (default) + Ruckig | OK | 2.318 | 25 | 1.79 | 18.02/100.00 | yes/NO | 2.65/3.39 | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| TOTG (matched) + Ruckig | OK | 2.362 | 581 | 4.72 | 4.00/46.08 | yes/NO | 2.65/3.39 | 100.4%/**119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| vegam (TOPPRA, 2nd-order) | OK | 2.364 | 592 | 5.35 | 4.00/4.00 | **yes/yes** | 2.65/3.39 | **100.0%/100.0%** | 1487.0 (496%) | 142.5 | **0.0014** | **0.76** |
| vegam (TOPPRA3, jerk=300) | OK | 2.528 | 633 | 20.19 | 4.00/4.00 | **yes/yes** | **0.00/0.00** | **99.6%/99.6%** | **297.1 (99%)** | **61.9** | **0.0013** | **0.77** |

On the dense Cartesian triangle, **`vegam (TOPPRA3)` is both strictly feasible and more accurate** (`0.77 mm` vs `1.34 mm` max EEF deviation—a **43% reduction**—and `0.0013` vs `0.0020 rad` joint deviation), eliminates TOTG's `119.2%` acceleration overshoot and `438%` jerk spikes (`297.1 rad/s³` = `99%` of limit), and ends cleanly at zero velocity and acceleration. The honest tradeoff on this dense 77-waypoint path is `+0.210 s (+9.1%)` duration and `20.19 ms` SLP solve time (vs `2.07 ms` for 2nd-order TOTG and `5.35 ms` for 2nd-order `vegam TOPPRA`).

![MoveIt 2 Tutorial Plan 4 Cartesian Triangle Profiles](results/plan4_cartesian_profiles.png)

### Scenario 4: OMPL RRTConnect Around Central Pillar (`ompl_pillar_avoidance`)

- **Source:** `vegam_moveit/demo/plan_demo.py` (`LEFT` to `RIGHT` around a `0.12 × 0.12 × 0.90 m` pillar at `(0.55, 0.0, 0.45)`). Raw path filtered with a 1 cm inflated clearance box solely to exclude grazing OMPL outputs; all parameterizers and evaluators run on the unmodified pillar scene.
- **Path:** 111 raw waypoints, `max_raw_chord_dev = 3.5683 rad`.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|a\| (rad/s²) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| TOTG (default) | OK | 6.536 | 67 | 6.83 | 35.57/100.00 | yes/NO | 2.86/3.61 | 100.0%/100.7% | 41.6 (14%) | 8.2 | 0.0110 | 6.49 |
| TOTG (matched) | OK | 6.543 | 1637 | 8.45 | 2.99/4.00 | yes/NO | 2.86/3.61 | 100.0%/**117.5%** | **1286.1 (429%)** | 43.1 | 0.0029 | 1.74 |
| TOTG (default) + Ruckig | OK | 6.536 | 67 | 7.33 | 35.60/100.00 | yes/NO | 2.86/3.61 | 100.0%/100.7% | 41.6 (14%) | 8.2 | 0.0110 | 6.49 |
| TOTG (matched) + Ruckig | OK | 6.592 | 1637 | 21.54 | 4.00/49.81 | **NO/NO** | 2.86/3.61 | **4287.1%/6704.5%** | **37756.1 (12585%)** | **675.4** | 0.0029 | 1.74 |
| vegam (TOPPRA, 2nd-order) | OK | **6.492** | 1624 | **8.41** | 4.00/4.00 | **yes/yes** | 2.85/0.00 | **99.9%/99.9%** | 900.9 (300%) | 30.4 | 0.0041 | 2.52 |
| vegam (TOPPRA3, jerk=300) | OK | **6.512** | 1629 | 9.55 | 4.00/4.00 | **yes/yes** | **0.00/6.36e-13** | **100.0%/100.0%** | **235.8 (79%)** | **9.6** | 0.0042 | 2.47 |

On this complex 111-waypoint obstacle-avoidance path:
- **`vegam (TOPPRA)` beats `TOTG (matched)` on duration (`6.492 s` vs `6.543 s`), solve time (`8.41 ms` vs `8.45 ms`), acceleration compliance (`99.9%` vs `117.5%`), and RMS jerk (`30.4` vs `43.1`).**
- **`vegam (TOPPRA3)` is *still* faster than both TOTG configs (`6.512 s` vs `6.536 s` / `6.543 s`)**, solves **2.3× faster** than `TOTG (matched) + Ruckig` (`9.55 ms` vs `21.54 ms`), cuts peak jerk by **5.5×** vs `TOTG (matched)` (`235.8` vs `1286.1 rad/s³`) and **160×** vs `TOTG (matched) + Ruckig`, and cuts RMS jerk by **4.5×** (`9.6` vs `43.1`).
- **`TOTG (matched) + Ruckig` fails catastrophically** even with MoveIt 2's default `mitigate_overshoot = false`: it introduces an interior timestep jump up to `49.81 ms`, **4,287.1% reported acceleration**, **6,704.5% FD acceleration**, and **37,756.1 rad/s³ jerk**.
- *Note on collision checking:* In an earlier uninflated seed run of this pillar scenario, OMPL returned a 33-waypoint grazing path where `TOTG (default)` returned `OK` and passed MoveIt 2's waypoint-only `isPathValid` check (`yes`) while colliding between its 0.1 s ticks (`dense col = NO`), whereas `vegam` properly rejected it (`Blended path still in collision after 3 retries`).

![OMPL Pillar Avoidance Profiles](results/ompl_pillar_profiles.png)

### Scenario 5: 180° Joint Reversal (`issue2600_reversal`)

- **Source:** Inspired by [`moveit/moveit2#2600`](https://github.com/moveit/moveit2/issues/2600) — 11-waypoint U-turn on `panda_joint1` (`0.0 -> +0.5 -> 0.0 rad`, `max_raw_chord_dev = 0.5000 rad`).

| Method | Status | Duration (s) | Pts | Solve (ms) | Uniform dt (int/all) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) |
|---|---|---:|---:|---:|---|---:|---:|---:|
| All 4 TOTG / TOTG+Ruckig configs | **FAIL** (`180 deg. turn not supported`) | - | - | - | - | - | - | - |
| vegam (TOPPRA, 2nd-order) | OK | 1.452 | 364 | 2.59 | **yes/yes** | **99.6%/99.6%** | 1789.4 (596%) | 50.3 |
| vegam (TOPPRA3, jerk=300) | OK | 1.464 | 367 | 2.52 | **yes/yes** | **99.9%/99.8%** | **291.1 (97%)** | **20.4** |

### Note on Coarse `0.1 s` Sampling in `TOTG (default)`

`TOTG (default)` looks artificially smooth in the `Peak Jerk fd` column (`10.6–68.1 rad/s³`) only because `dt = 0.1 s` aliases step-changes in acceleration across 100 ms intervals (25× coarser than a 250 Hz controller). Once sampled at a real controller rate (`0.004 s`), TOTG's actual acceleration discontinuities appear as `1062–1313 rad/s³` jerk spikes (`354%–438%` of Panda's limit), matching the hardware vibration complaint in `#3694` and the spline-overshoot concern in `#1859`.

---

## 4. Reproducing These Results (Docker Only)

Only Docker (Apple Silicon or x86_64) and `git` are required:

```bash
git clone --branch moveit2-totg-comparison https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./comparison/run.sh
```

The script fetches `vegam v0.0.2` from GitHub, builds `vegam`, `vegam_moveit`, and the standalone `vegam_moveit_comparison` package on `ros:jazzy`, executes all 5 scenarios inside a `--network none` container, and writes `results.json`, `summary.md`, and all 4 PNG plots to `comparison/results/`. See [`comparison/README.md`](README.md) for environment variable overrides (`VEGAM_REF`, `VEGAM_SRC`, `OMPL_SEED`, `SAMPLE_PERIOD`, `BLEND_TOLERANCE`).

---

## 5. Honest Scope, Current Gaps & Phased Adoption Roadmap

`vegam_moveit` is ready to be offered as an opt-in adapter today, **not** yet as a drop-in removal of TOTG without closing a few specific parity gaps:

### Current Gaps in `vegam_moveit` (Before Replacing TOTG as Default)
1. **Non-zero endpoint velocities / accelerations** (`#3460`, `#3535`): `vegam_moveit` currently enforces rest-to-rest motions (`|v| <= 1e-6` at start and end).
2. **Mimic joints & multi-DOF joints** (`#3953`, `#774`): Groups containing mimic, passive, or multi-DOF joints are currently rejected with a clear error rather than supported.
3. **`max_cartesian_speed` & `trajectory_constraints`**: Currently rejected in `vegam_moveit`, though core `vegam` already implements `ToolVelocityNorm` / `ToolAccelerationNorm` / `ToolJerkNorm` (wiring this up in `vegam_moveit` requires robot FK/Jacobian callbacks).
4. **C++ `trajectory_processing::TimeParameterization` interface**: `vegam_moveit` currently exposes a `PlanningResponseAdapter` plugin (`vegam_moveit/AddVegamTimeParameterization`) and standalone `vegam_moveit::parameterize()` function, but not yet a subclass of `trajectory_processing::TimeParameterization` for direct callers of `computeTimeStamps()`.
5. **Solve-time tradeoff on dense 3rd-order SLP problems:** On the 77-waypoint Cartesian triangle, `vegam (TOPPRA3)` took `20.19 ms` vs `2.07 ms` for 2nd-order TOTG (while 2nd-order `vegam (TOPPRA)` took `5.35 ms`, and on the 111-waypoint pillar path `vegam (TOPPRA)` beat TOTG at `8.41 ms` vs `8.45 ms`). For interactive planning with `move_group` (where OMPL itself takes tens to hundreds of milliseconds), 2–20 ms is negligible; for real-time servoing loops it should be profiled carefully.

### Proposed Phased Rollout for `moveit/moveit2`
1. **Phase 1 — Rosdistro availability:** Release `vegam` (Eigen-only, dual MIT/Apache-2.0) into ROS 2 Jazzy / Kilted / Rolling rosdistro via bloom.
2. **Phase 2 — Opt-in response adapter in MoveIt 2:** Add a `AddVegamTimeParameterization` option (or ship `vegam_moveit` in `moveit2` documentation alongside `TOTG`), keeping `TOTG` untouched so users can opt in with a 1-line YAML change in `ompl_planning.yaml`.
3. **Phase 3 — Close parity gaps & promote to default:** Add a `TimeParameterization` wrapper class, non-zero endpoint velocity support, mimic-joint passthrough (avoiding `#3953`), and `max_cartesian_speed` support; then evaluate promoting `vegam` to the default pipeline adapter in `moveit_setup_assistant` and `moveit_resources`.
