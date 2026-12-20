# Proposal: Adding `vegam` (`TOPPRA` / `TOPPRA3`) to MoveIt 2 as a Replacement for TOTG

## Executive Summary

MoveIt 2's documentation (`time_parameterization_tutorial.rst`) currently states that the framework ships **only one** time-parameterization algorithm—Tobias Kunz's 2012 **Time-Optimal Trajectory Generation (TOTG)**—and that **none** of its time-parameterization algorithms enforce jerk limits. To limit jerk, MoveIt 2 recommends chaining a second adapter (`AddRuckigTrajectorySmoothing`) after TOTG.

This document makes the engineering case for adopting [**vegam**](https://github.com/hashb/vegam) (via [`vegam_moveit`](https://github.com/hashb/vegam_moveit)) as a modern, Eigen-only C++17 replacement for TOTG:

1. **Verified pain points in `moveit/moveit2`:** Over a dozen open issues document acceleration limit violations, near-zero-timestep numerical blowups, nonzero endpoint velocities/accelerations, missing jerk limits, broken TOTG+Ruckig chaining, inconsistent timesteps, and unvalidated corner blends.
2. **Head-to-head results on unmodified MoveIt 2 Panda examples (ROS 2 Jazzy, MoveIt `2.12.4`, `vegam v0.0.2`):**
   - On MoveIt 2 Tutorial **Plan 6** (`ompl_obstacle`), **Plan 6 scaled (`0.5×`)**, **Plan 4** (Cartesian triangle), and a multi-corner **OMPL pillar-avoidance** path (39 waypoints), `TOTG (matched: tol=0.01, dt=0.004)` violates finite-difference acceleration limits by **+14.7% to +25.0%** (`114.7%–125.0%` of limit) and violates Panda's own `joint_limits.yaml` jerk limit (`300 rad/s³`) by **3.5× to 5.9×** (`1063–1769 rad/s³`).
   - Adding MoveIt 2's official `AddRuckigTrajectorySmoothing` adapter (default `mitigate_overshoot = false`) **leaves interior jerk spikes and FD acceleration violations untouched** across all 4 feasible scenarios, stretches the final timestep unevenly (`14.23–46.08 ms`), and on other OMPL seeds triggers severe interior corruption (see code note below).
   - On a **180° joint reversal** (cf. `#2600`), all four TOTG configurations **fail outright**.
   - **`vegam (TOPPRA3)`** solves all 5 scenarios cleanly, stays **≤ 100.0% of every velocity, acceleration, and jerk limit** (reported and finite-difference), produces **exact zero endpoint velocity and acceleration**, emits **strictly uniform 4.00 ms controller-rate samples including the final step**, and with `collinear_tolerance = 0.005` on the dense 77-waypoint Cartesian triangle is **faster than TOTG in duration (`2.252 s` vs `2.318 s`)** with **2.2× lower RMS jerk (`32.4` vs `72.3 rad/s³`)**.
3. **100% reproducible in Docker:** One command (`./comparison/run.sh`) fetches `vegam v0.0.2`, builds everything inside `ros:jazzy`, runs all 10 methods across all 5 scenarios, and regenerates the tables and plots below.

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

> **Code-level bug note on `ruckig_traj_smoothing.cpp`:**
> - With the default adapter (`mitigate_overshoot = false`), an earlier 111-waypoint OMPL pillar run (different OMPL seed path) still produced an interior timestep jump to `49.81 ms`, **4,287.1% reported / 6,704.5% FD acceleration**, and **37,756.1 rad/s³ (12,585%) jerk**.
> - When direct C++ callers pass `mitigate_overshoot = true`, `runRuckig()` / `extendTrajectoryDuration()` stretches only the failing segment by `1.1^n` up to `MAX_DURATION_EXTENSION_FACTOR = 50.0` (reaching `54.76×` original `dt`) while leaving adjacent segments untouched. When exhausted, `runRuckig()` logs an `[ERROR]` and **still returns `true`** whenever `ruckig_result` is `Working` or `Finished` (producing a `5.476 s` single-segment stall on Plan 6 `dt=0.1` and `150.6%–213.3%` reported / `8,447%–11,894%` FD acceleration on Plan 6 `dt=0.004` in our diagnostic run).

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
| **Corner blend continuity** | $C^1$ circular blends (curvature jumps at blend boundaries) | Inherits TOTG's $C^1$ path | $C^2$ polynomial blends + optional `collinear_tolerance` & `vegam::smoothPath` |
| **Native jerk limits** | No | Separate post-pass (fragile; see `#2556`, `#3701`) | Yes — joint jerk solved natively via TOPPRA3 (`ToolJerk` / `TorqueRate` also exist in core `vegam`) |
| **Output time grid** | Resampled at `resample_dt` (default `0.1 s`); shorter final step | Can mutate individual `dt` values unevenly | Exact uniform controller period (`cycle_time`, e.g., `0.004 s`) including final step |
| **180° joint reversals** | Rejected (`Path::create` fails) | Rejected (depends on TOTG) | Supported natively |
| **Scene validation & blend retry** | None inside TOTG; `ValidateSolution` only checks output waypoints | None | Dense pre-solve spatial validation + automatic tolerance halving retries + post-solve check |
| **Post-sampling limit certification** | None | Clamps input state only; can return violating output | Checks every controller-rate sample against vel/acc/jerk limits (`1e-6` margin) and rejects violations |
| **Missing joint limits** | Fails or uses defaults | Silently falls back to angular defaults (`#3780`, `#3781`) | Explicit error; rejects partial jerk configs rather than silently ignoring configured bounds |
| **Rest-to-rest endpoints** | Nonzero `qd[0]`/`qdd[0]`/`qdd[end]` on Jazzy (`#3014`) | Inherits TOTG endpoints | Exact zero endpoint velocity (and zero acceleration in TOPPRA3) |
| **Dependencies & license** | In-tree (BSD) | External `ruckig` (MIT) | C++17, **Eigen-only**, dual **MIT / Apache-2.0** |

---

## 3. Quantitative Comparison on Official MoveIt 2 Examples

All benchmarks run inside Docker (`ros:jazzy`, MoveIt `2.12.4`, `vegam v0.0.2`) using the unmodified `moveit_resources_panda_moveit_config` robot model and `joint_limits.yaml` (`panda_arm`, 7 joints, `max_jerk = 300 rad/s³` on every joint). Each method receives a fresh deep copy of the **exact same raw geometric `RobotTrajectory`**.

We test 10 configurations: the 4 MoveIt 2 baselines plus 6 `vegam_moveit` configurations covering default blending (`collinear_tolerance = 1e-6`), knot simplification (`collinear_tolerance = 0.005`), and post-blend smoothing (`blend_tolerance = 0.005`, `collinear_tolerance = 0.005`, `smooth_tolerance = 0.005` — keeping the total `0.01 rad` per-joint deviation budget matched to `TOTG (matched)`).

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
| TOTG (default: tol=0.1, dt=0.1) | OK | 1.732 | 19 | 0.30 | 31.57/100.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13/2.13 | 81.3%/82.0% | 100.0%/100.6% | 42.5 (14%) | 5.5 | yes/yes |
| TOTG (matched: tol=0.01, dt=0.004) | OK | 1.732 | 434 | 0.57 | 3.57/4.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13/2.13 | 84.6%/84.6% | 100.0%/**114.7%** | **1063.4 (354%)** | 27.7 | yes/yes |
| TOTG (default) + Ruckig | OK | 1.732 | 19 | 0.42 | 31.61/100.00 | yes/NO | 2.13e-03/1.46e-16 | 2.13/2.13 | 81.3%/82.0% | 100.0%/100.6% | 42.5 (14%) | 5.5 | yes/yes |
| TOTG (matched) + Ruckig | OK | 1.759 | 434 | 3.10 | 4.00/30.80 | yes/NO | 2.13e-03/1.46e-16 | 2.13/2.13 | 84.6%/84.6% | 100.0%/**114.7%** | **1063.4 (354%)** | 27.5 | yes/yes |
| vegam (TOPPRA, 2nd-order) | OK | 1.732 | 434 | 2.33 | 4.00/4.00 | **yes/yes** | 0.00/0.00 | 2.13/0.00 | 84.4%/84.5% | **100.0%/100.0%** | 1062.9 (354%) | 31.0 | yes/yes |
| vegam (TOPPRA3, jerk=300) | OK | 1.748 | 438 | 2.51 | 4.00/4.00 | **yes/yes** | **0.00/9.35e-17** | **0.00/2.03e-13** | 83.2%/83.3% | **99.6%/99.6%** | **255.0 (85%)** | **14.3** | yes/yes |

*(On collinear paths there are no interior corners, so `col=0.005` and `col+smooth=0.005` skip smoothing and match the default `vegam` rows identically; see [`results/summary.md`](results/summary.md) for all 10 rows.)*

![MoveIt 2 Tutorial Plan 6 Profiles](results/plan6_ompl_profiles.png)

### Scenario 2: MoveIt 2 Tutorial Plan 6 — Scaled `vel=0.5, acc=0.5` (`plan6_ompl_scaled_05`)

- Reuses the exact same 14-waypoint raw path as Scenario 1 with `max_velocity_scaling_factor = 0.5`, `max_acceleration_scaling_factor = 0.5`.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Peak Vel % (rep/fd) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|
| TOTG (default) | OK | 2.489 | 26 | 0.54 | 88.62/100.00 | yes/NO | 100.0%/100.0% | 100.0%/100.6% | 10.6 (4%) | 1.6 |
| TOTG (matched) | OK | 2.489 | 624 | 0.88 | 0.62/4.00 | yes/NO | 100.0%/100.0% | 100.0%/**116.0%** | 265.9 (89%) | 8.2 |
| TOTG (default) + Ruckig | OK | 2.489 | 26 | 0.58 | 88.63/100.00 | yes/NO | 100.0%/100.0% | 100.0%/100.6% | 10.6 (4%) | 1.6 |
| TOTG (matched) + Ruckig | OK | 2.502 | 624 | 4.08 | 4.00/14.23 | yes/NO | 100.0%/100.0% | 100.0%/**116.0%** | 265.9 (89%) | 8.2 |
| vegam (TOPPRA, 2nd-order) | OK | 2.492 | 624 | 3.12 | 4.00/4.00 | **yes/yes** | 99.9%/99.9% | **99.7%/99.7%** | 213.6 (71%) | 6.8 |
| vegam (TOPPRA3, jerk=300) | OK | 2.508 | 628 | 3.25 | 4.00/4.00 | **yes/yes** | 99.9%/99.9% | **99.8%/99.7%** | **106.5 (35%)** | **4.8** |

### Scenario 3: MoveIt 2 Tutorial Plan 4 — Cartesian Triangle & Dense-Waypoint Smoothing (`plan4_cartesian_triangle`)

- **Source:** `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp` (Plan 4)
- **Path:** 77 raw waypoints (`eef_step = 0.01 m`, `cartesian_fraction = 100.00%`, `max_raw_chord_dev = 0.3879 rad`, deterministic IK seed).

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|a\| (rad/s²) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| TOTG (default) | OK | 2.318 | 25 | 2.02 | 17.88/100.00 | yes/NO | 2.65/3.39 | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| TOTG (matched) | OK | 2.318 | 581 | 2.08 | 1.88/4.00 | yes/NO | 2.65/3.39 | 100.4%/**119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| TOTG (default) + Ruckig | OK | 2.318 | 25 | 2.10 | 18.02/100.00 | yes/NO | 2.65/3.39 | 100.2%/100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| TOTG (matched) + Ruckig | OK | 2.362 | 581 | 4.77 | 4.00/46.08 | yes/NO | 2.65/3.39 | 100.4%/**119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| vegam (TOPPRA, `col=1e-6`) | OK | 2.364 | 592 | 5.38 | 4.00/4.00 | yes/yes | 2.65/3.39 | 100.0%/100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 |
| vegam (TOPPRA3, `col=1e-6`) | OK | 2.528 | 633 | 20.12 | 4.00/4.00 | yes/yes | **0.00/0.00** | 99.6%/99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 |
| vegam (TOPPRA, `col=0.005`) | OK | 2.248 | 563 | 3.95 | 4.00/4.00 | yes/yes | 2.54/0.00 | 100.0%/100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 |
| vegam (TOPPRA3, `col=0.005`) | OK | **2.252** | 564 | **8.40** | 4.00/4.00 | yes/yes | **0.00/0.00** | **99.9%/99.9%** | **298.3 (99%)** | **32.4** | 0.0081 | 4.39 |
| vegam (TOPPRA, `col+smooth=0.005`) | OK | **2.196** | 550 | 12.85 | 4.00/4.00 | yes/yes | 2.53/0.00 | **99.7%/99.7%** | 991.7 (331%) | **48.2** | 0.0094 | 5.88 |
| vegam (TOPPRA3, `col+smooth=0.005`) | OK | 2.332 | 584 | 29.02 | 4.00/4.00 | yes/yes | **0.00/0.00** | **99.8%/99.7%** | **297.5 (99%)** | **37.4** | 0.0092 | 5.65 |

#### Why Default `blendedWaypoints` Jittered on Plan 4 — And How `collinear_tolerance` + `smoothPath` Fixes It

MoveIt's `computeCartesianPath` outputs 76 unique joint-space waypoints spaced `~0.033 rad` apart, curving smoothly by `1.4°–1.9°` at every waypoint (plus the two triangle corners at `80.9°` and `140.1°`). With the default `collinear_tolerance = 1e-6`, `blendedWaypoints` keeps all ~74 tiny knots and inserts back-to-back degree-6 $C^2$ blends (92 segments), each forcing $q''(s) = 0$ at both ends. That turns a smooth curve into a ~60 Hz curvature washboard (`0 ↔ 1.875 × κ_true`), causing 2nd-order `TOPPRA` to sawtooth and forcing `TOPPRA3` to ripple and slow down (`2.528 s`, `20.12 ms` solve).

Two existing `vegam` features—now exposed in `vegam_moveit::Options` as `collinear_tolerance` and `smooth_tolerance`—eliminate that washboard within the exact same `0.01 rad` total per-joint deviation budget:

- **`collinear_tolerance = 0.005` alone** collapses the 74 tiny `1.7°` knots into 14 segments: `TOPPRA3` drops from `2.528 s` → **`2.252 s`** (faster than TOTG's `2.318 s`), solve time drops `20.12 ms` → **`8.40 ms`**, and RMS jerk drops nearly in half (`61.9` → **`32.4 rad/s³`**, **2.2× smoother than TOTG's `72.3`**).
- **`blend=0.005 + col=0.005 + smoothPath=0.005`** removes the zero-curvature dips between blends entirely, eliminating the 60 Hz sawtooth even on 2nd-order `TOPPRA` (`RMS jerk: 142.5 → 48.2 rad/s³`, **3× lower**, and fastest duration of all 10 methods at **`2.196 s`**), and leaves `TOPPRA3` smooth across all three legs (`RMS jerk: 37.4 rad/s³`).
- The explicit tradeoff is path deviation: `4.39–5.65 mm` EEF dev (`0.0081–0.0092 rad` joint dev, still strictly inside the `0.01 rad` budget) vs `0.77 mm` with `collinear_tolerance = 1e-6`. Users doing high-precision Cartesian surface tracking can keep a tighter `collinear_tolerance`.

![Plan 4 TOPPRA3 Before vs After Smoothing](results/plan4_smoothing_toppra3.png)

![Plan 4 TOPPRA 2nd-Order Before vs After Smoothing](results/plan4_smoothing_toppra.png)

![MoveIt 2 Tutorial Plan 4 Cartesian Triangle Profiles](results/plan4_cartesian_profiles.png)

### Scenario 4: OMPL RRTConnect Around Central Pillar (`ompl_pillar_avoidance`)

- **Source:** `vegam_moveit/demo/plan_demo.py` (`LEFT` to `RIGHT` around a `0.12 × 0.12 × 0.90 m` pillar at `(0.55, 0.0, 0.45)`). Raw path filtered with a 1 cm inflated clearance box solely to exclude grazing OMPL outputs; all parameterizers and evaluators run on the unmodified pillar scene.
- **Path:** 39 raw waypoints, `max_raw_chord_dev = 1.8566 rad`.

| Method | Status | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|a\| (rad/s²) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|
| TOTG (default) | OK | 3.509 | 37 | 1.35 | 8.77/100.00 | yes/NO | 3.54/2.94 | 100.0%/100.4% | 70.8 (24%) | 10.7 | 0.0091 | 2.42 |
| TOTG (matched) | OK | 3.579 | 896 | 1.81 | 3.41/4.00 | yes/NO | 3.54/2.94 | 100.0%/**125.0%** | **1769.0 (590%)** | 58.2 | 0.0052 | 1.73 |
| TOTG (default) + Ruckig | OK | 3.509 | 37 | 1.54 | 9.18/100.00 | yes/NO | 3.54/2.94 | 100.0%/100.4% | 70.8 (24%) | 10.7 | 0.0091 | 2.42 |
| TOTG (matched) + Ruckig | OK | 3.618 | 896 | 6.85 | 4.00/41.86 | yes/NO | 3.54/2.94 | 100.0%/**125.0%** | **1769.0 (590%)** | 57.9 | 0.0052 | 1.73 |
| vegam (TOPPRA, 2nd-order) | OK | **3.500** | 876 | 3.89 | 4.00/4.00 | **yes/yes** | 3.54/2.94 | **100.0%/100.0%** | 1723.9 (575%) | 41.1 | 0.0087 | 2.84 |
| vegam (TOPPRA3, jerk=300) | OK | 3.512 | 879 | 5.14 | 4.00/4.00 | **yes/yes** | **0.00/0.00** | **99.9%/99.9%** | **273.0 (91%)** | **16.1** | 0.0086 | 2.85 |
| vegam (TOPPRA, `col+smooth=0.005`) | OK | **3.488** | 873 | 11.07 | 4.00/4.00 | **yes/yes** | 3.54/2.94 | **99.9%/99.9%** | 978.5 (326%) | 40.6 | 0.0094 | 2.64 |
| vegam (TOPPRA3, `col+smooth=0.005`) | OK | **3.484** | 872 | 19.09 | 4.00/4.00 | **yes/yes** | **0.00/0.00** | **100.0%/99.9%** | **298.4 (99%)** | **22.8** | 0.0094 | 2.64 |

*(Because OMPL paths have sharp sparse corners rather than dense 1.7° curves, `col=0.005` produces identical output to `col=1e-6` here.)*

- **`vegam (TOPPRA3)` is faster in duration than `TOTG (matched)` (`3.512 s` vs `3.579 s`), solves faster than `TOTG (matched) + Ruckig` (`5.14 ms` vs `6.85 ms`), cuts peak jerk by `6.5×` (`273.0` vs `1769.0 rad/s³`), cuts RMS jerk by `3.6×` (`16.1` vs `58.2`), and achieves exact zero endpoint velocity and acceleration.**
- Adding `smoothPath` drops duration even further to **`3.484 s`** (fastest of all 10 methods) while cutting 2nd-order `TOPPRA`'s peak jerk from `1723.9` down to `978.5 rad/s³`.
- *Note on collision checking:* In an earlier uninflated seed run of this pillar scenario, OMPL returned a 33-waypoint grazing path where `TOTG (default)` returned `OK` and passed MoveIt 2's waypoint-only `isPathValid` check (`yes`) while colliding between its 0.1 s ticks (`dense col = NO`), whereas `vegam` properly rejected it (`Blended path still in collision after 3 retries`).

![OMPL Pillar Avoidance Profiles](results/ompl_pillar_profiles.png)

### Scenario 5: 180° Joint Reversal (`issue2600_reversal`)

- **Source:** Inspired by [`moveit/moveit2#2600`](https://github.com/moveit/moveit2/issues/2600) — 11-waypoint U-turn on `panda_joint1` (`0.0 -> +0.5 -> 0.0 rad`, `max_raw_chord_dev = 0.5000 rad`).

| Method | Status | Duration (s) | Pts | Solve (ms) | Uniform dt (int/all) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd (rad/s³) |
|---|---|---:|---:|---:|---|---:|---:|---:|
| All 4 TOTG / TOTG+Ruckig configs | **FAIL** (`180 deg. turn not supported`) | - | - | - | - | - | - | - |
| vegam (TOPPRA, 2nd-order) | OK | 1.452 | 364 | 2.67 | **yes/yes** | **99.6%/99.6%** | 1789.4 (596%) | 50.3 |
| vegam (TOPPRA3, jerk=300) | OK | 1.464 | 367 | 2.71 | **yes/yes** | **99.9%/99.8%** | **291.1 (97%)** | **20.4** |
| vegam (TOPPRA3, `col+smooth=0.005`) | OK | 1.464 | 367 | 12.30 | **yes/yes** | **99.9%/99.6%** | **298.0 (99%)** | 23.5 |

### Note on Coarse `0.1 s` Sampling in `TOTG (default)`

`TOTG (default)` looks artificially smooth in the `Peak Jerk fd` column (`10.6–70.8 rad/s³`) only because `dt = 0.1 s` aliases step-changes in acceleration across 100 ms intervals (25× coarser than a 250 Hz controller). Once sampled at a real controller rate (`0.004 s`), TOTG's actual acceleration discontinuities appear as `1063–1769 rad/s³` jerk spikes (`354%–590%` of Panda's limit), matching the hardware vibration complaint in `#3694` and the spline-overshoot concern in `#1859`.

---

## 4. Reproducing These Results (Docker Only)

Only Docker (Apple Silicon or x86_64) and `git` are required:

```bash
git clone --branch moveit2-totg-comparison https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./comparison/run.sh
```

The script fetches `vegam v0.0.2` from GitHub, builds `vegam`, `vegam_moveit`, and the standalone `vegam_moveit_comparison` package on `ros:jazzy`, executes all 10 methods × 5 scenarios inside a `--network none` container, and writes `results.json`, `summary.md`, and all 6 PNG plots to `comparison/results/`. See [`comparison/README.md`](README.md) for environment variable overrides (`VEGAM_REF`, `VEGAM_SRC`, `OMPL_SEED`, `SAMPLE_PERIOD`, `BLEND_TOLERANCE`).

---

## 5. Honest Scope, Current Gaps & Phased Adoption Roadmap

`vegam_moveit` is ready to be offered as an opt-in adapter today, **not** yet as a drop-in removal of TOTG without closing a few specific parity gaps:

### Current Gaps in `vegam_moveit` (Before Replacing TOTG as Default)
1. **Non-zero endpoint velocities / accelerations** (`#3460`, `#3535`): `vegam_moveit` currently enforces rest-to-rest motions (`|v| <= 1e-6` at start and end).
2. **Mimic joints & multi-DOF joints** (`#3953`, `#774`): Groups containing mimic, passive, or multi-DOF joints are currently rejected with a clear error rather than supported.
3. **`max_cartesian_speed` & `trajectory_constraints`**: Currently rejected in `vegam_moveit`, though core `vegam` already implements `ToolVelocityNorm` / `ToolAccelerationNorm` / `ToolJerkNorm` (wiring this up in `vegam_moveit` requires robot FK/Jacobian callbacks).
4. **C++ `trajectory_processing::TimeParameterization` interface**: `vegam_moveit` currently exposes a `PlanningResponseAdapter` plugin (`vegam_moveit/AddVegamTimeParameterization`) and standalone `vegam_moveit::parameterize()` function, but not yet a subclass of `trajectory_processing::TimeParameterization` for direct callers of `computeTimeStamps()`.
5. **Path-deviation vs smoothness tuning for dense Cartesian paths:** Keeping `collinear_tolerance = 1e-6` guarantees tight path tracking (`0.77 mm` on Plan 4) at the cost of degree-6 blend curvature ripple; setting `collinear_tolerance = 0.005` eliminates the ripple and beats TOTG on duration and smoothness (`2.252 s`, `32.4 rad/s³` RMS jerk) while staying inside `0.01 rad` joint deviation (`4.39 mm` EEF dev).
6. **Solve-time tradeoff on dense 3rd-order SLP problems:** With `collinear_tolerance = 0.005`, `vegam (TOPPRA3)` solved Plan 4 in `8.40 ms` (vs `20.12 ms` with `col=1e-6` and `2.08 ms` for 2nd-order TOTG); adding `smoothPath` brought solve time to `29.02 ms`. For interactive planning with `move_group`, 3–29 ms is negligible; for real-time servoing loops it should be profiled carefully.

### Proposed Phased Rollout for `moveit/moveit2`
1. **Phase 1 — Rosdistro availability:** Release `vegam` (Eigen-only, dual MIT/Apache-2.0) into ROS 2 Jazzy / Kilted / Rolling rosdistro via bloom.
2. **Phase 2 — Opt-in response adapter in MoveIt 2:** Add a `AddVegamTimeParameterization` option (or ship `vegam_moveit` in `moveit2` documentation alongside `TOTG`), keeping `TOTG` untouched so users can opt in with a 1-line YAML change in `ompl_planning.yaml`.
3. **Phase 3 — Close parity gaps & promote to default:** Add a `TimeParameterization` wrapper class, non-zero endpoint velocity support, mimic-joint passthrough (avoiding `#3953`), and `max_cartesian_speed` support; then evaluate promoting `vegam` to the default pipeline adapter in `moveit_setup_assistant` and `moveit_resources`.
