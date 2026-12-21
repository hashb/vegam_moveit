# Proposal: `vegam` as an Experimental Time Parameterizer in MoveIt 2

> **How to read this document.** Five layers, from a one-minute summary to the full benchmark and a staged adoption plan. Layers 1–3 give the problem and the solution. Layer 4 has the evidence. Layer 5 is the ask: what is already done, what remains before an experimental upstream PR, and what remains before `vegam` could replace TOTG as the default.

---

## Layer 1 — Executive Summary *(1 minute)*

MoveIt 2 ships one built-in time parameterizer: Kunz & Stilman's 2012 **TOTG**. It does not enforce jerk limits, and it does not check the samples it actually emits against the kinematic limits. The documented jerk workaround is to chain `AddRuckigTrajectorySmoothing` after TOTG. That chain leaves interior jerk spikes untouched, and in our benchmark it breaks an ordinary OMPL path.

[**vegam**](https://github.com/hashb/vegam) is a C++17 time-optimal path parameterization library that depends only on Eigen and is dual-licensed MIT / Apache-2.0. It is integrated through [`vegam_moveit`](https://github.com/hashb/vegam_moveit) and offers 2nd-order (`TOPPRA`) and native jerk-limited 3rd-order (`TOPPRA3`) parameterization. We propose it as an **opt-in experimental parameterizer** alongside TOTG, with no change for existing TOTG users.

### Headline scorecard (MoveIt 2 default `0.1 rad` budget, Panda, Jazzy, MoveIt `2.12.4`)

| Scenario | TOTG (`tol=0.1, dt=0.004`) | TOTG + Ruckig (default adapter) | `vegam TOPPRA3` (`tol=0.1, col=0.05`) | `vegam TOPPRA3` (`tol=0.1, smooth=0.05`) |
|---|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.729 s` · **110.9%** FD acc · **354%** jerk | `1.756 s` · **110.9%** FD acc · **354%** jerk | `1.744 s` · 99.7% acc · 85% jerk | `1.744 s` · 99.7% acc · 85% jerk |
| **Plan 6: OMPL (0.5×)** | `2.483 s` · **112.0%** FD acc · 88% jerk | `2.484 s` · **2225.0%** FD acc · **1809%** jerk | `2.500 s` · 99.9% acc · 36% jerk | `2.500 s` · 99.9% acc · 36% jerk |
| **Plan 4: Cartesian triangle** | `2.318 s` · **119.2%** FD acc · **438%** jerk | `2.362 s` · **119.2%** FD acc · **438%** jerk | **`1.976 s` (−15%)** · 99.7% acc · 96% jerk | **`1.672 s` (−28%)** · 99.7% acc · 99% jerk |
| **OMPL pillar (36 wps)** | `2.980 s` · **118.9%** FD acc · **484%** jerk | `3.022 s` · **1462.5%** acc · **3682%** jerk | **`2.896 s` (−3%)** · 99.9% acc · 90% jerk | **`2.880 s` (−3%)** · 99.8% acc · 99% jerk |
| **180° reversal (cf. `#2600`)** | **FAIL** | **FAIL** | `1.324 s` · 99.9% acc · 99% jerk | `1.324 s` · 99.3% acc · 99% jerk |

Percentages are peaks relative to the scaled joint limits. "FD" means the value was recomputed by finite differences from the emitted velocities, not taken from what the parameterizer reports.

![MoveIt 2 Default Tolerance (0.1 rad) Comparison Summary](results/summary_comparison.png)

### Bottom line
- **Within limits on every emitted sample.** Every `vegam TOPPRA3` run stays at or below 100.0% reported / 99.9% FD of every velocity, acceleration and jerk limit. Start/end velocity and acceleration are zero to within `1e-11`, on a uniform `4.00 ms` grid.
- **Duration: comparable or better.** On paths with corners, vegam is faster: Plan 4 is 15–28% faster and the pillar path 3% faster. On Plan 6, a straight-line path, it is 0.9% slower because it ramps jerk in and out. It is the only method that handles the 180° reversal. At the tight `0.01 rad` budget with the default `collinear_tolerance`, durations are within ±3% of TOTG.
- **Much smoother.** RMS jerk is 1.4×–3.3× lower than TOTG in every scenario and tier (1.9×–3.3× at 1.0× scale) when `collinear_tolerance ≥ 0.005` (the default). The `col=1e-6` raw baseline on Plan 4 shows what happens without it: only 1.2× lower RMS jerk and 9% slower.
- **Low-risk ask.** An opt-in plugin with no breaking changes, and a path to the default gated on real-robot evidence (Layer 5).
- **Reproduce with one command** (Docker, offline run on `ros:jazzy`): `./comparison/run.sh`

---

## Layer 2 — The Problem in MoveIt 2 Today *(3 minutes)*

MoveIt 2's own `time_parameterization_tutorial.rst` says two things: TOTG is the only time-parameterization algorithm, and none of the parameterizers enforce jerk limits. An audit of `moveit/moveit2` (December 2026) groups the recurring problems into four classes:

1. **Limit violations, numerical blowups and endpoint regressions.** TOTG has three problems here:
   - It emits extreme accelerations when the backward and forward integration curves splice at almost the same point.
   - On Jazzy it returns nonzero endpoint velocities and accelerations, which breaks trajectory concatenation.
   - It rejects 180° reversals outright.
2. **No native jerk limits, and a fragile Ruckig post-pass.** Real robots vibrate while decelerating. `AddRuckigTrajectorySmoothing` leaves interior jerk spikes in place and can produce uneven timesteps. In our benchmark it spikes to **1,462.5% acceleration** and **3,682% jerk** on a 36-waypoint OMPL path (and **2,225.0% FD acceleration** / **1,809% jerk** on the scaled Plan 6 run).
3. **A gap between the planned and the executable trajectory.** `ValidateSolution` never inspects velocity or acceleration. TOTG's default `0.1 s` sample spacing leaves `ros2_control` to fit splines between samples.
4. **Implementation debt.** Known bugs include mimic-joint indexing, a temporal constant subtracted from a spatial path position, and prismatic joints given angular default limits.

<details>
<summary><b>Issue tracker audit (20 issues)</b></summary>

| Category | Issue | State | Summary |
|---|---|---|---|
| Accel / numerical | [`#3565`](https://github.com/moveit/moveit2/issues/3565) | Open | Near-zero `time_step` (about 2.2e-16 s) at the backward-integration splice makes `getAcceleration()` divide by about 1e-16. Related PRs: `#3960`, `#4068`. |
| Accel / numerical | [`#3778`](https://github.com/moveit/moveit2/issues/3778) | Open | Panda commanded accelerations up to **2.75× `max_acceleration`** (`10.32` vs `3.75 rad/s²`) on Jazzy. The reporter calls TOTG "TOPP-RA". |
| Accel / numerical | [`#3779`](https://github.com/moveit/moveit2/issues/3779) | Open | `max_acceleration_scaling_factor` not honored by TOTG on Jazzy: peaks reach 1.1–1.4× the requested factor. |
| Accel / numerical | [`#2600`](https://github.com/moveit/moveit2/issues/2600) | Closed | `200 rad/s²` spike on a `0.2 rad/s²` limit for a 180° reversal. 180° turns remain unsupported. |
| Accel / numerical | [`#3014`](https://github.com/moveit/moveit2/issues/3014) | Open | First-point velocity/acceleration changed from zero to nonzero between Humble and Jazzy. |
| Accel / numerical | [`#810`](https://github.com/moveit/moveit2/issues/810) | Open | Position jump at the first waypoint violates the acceleration limit on hardware. |
| Accel / numerical | [`#2066`](https://github.com/moveit/moveit2/issues/2066) | Closed | Infinite loop when the max acceleration is zero. |
| Jerk / Ruckig | [`#3694`](https://github.com/moveit/moveit2/issues/3694) | Open | Vibration near stop; no parameterizer enforces jerk limits. |
| Jerk / Ruckig | [`#2556`](https://github.com/moveit/moveit2/issues/2556) | Open | `RuckigSmoothing::applySmoothing()` only alters the last waypoint of multi-waypoint paths. |
| Jerk / Ruckig | [`#3701`](https://github.com/moveit/moveit2/issues/3701) | Open | OMPL + TOTG + Ruckig emits inconsistent interior timesteps. |
| Jerk / Ruckig | [`#3780`](https://github.com/moveit/moveit2/issues/3780) | Open | Angular fallback `5.0 rad/s` applied to prismatic joints as `5.0 m/s`. Related PR: `#3783`. |
| Jerk / Ruckig | [`#3781`](https://github.com/moveit/moveit2/issues/3781) | Open | Angular fallback `10.0 rad/s²` applied to prismatic joints. |
| Jerk / Ruckig | [`#1960`](https://github.com/moveit/moveit2/issues/1960), [`#1966`](https://github.com/moveit/moveit2/issues/1966) | Closed | Ruckig smoothing lengthens trajectories unnecessarily. |
| Jerk / Ruckig | [`#766`](https://github.com/moveit/moveit2/issues/766) | Open | Refactor TODO in `ruckig_traj_smoothing.cpp`. |
| Realizability | [`#3849`](https://github.com/moveit/moveit2/issues/3849) | Open | `ValidateSolution` never inspects velocity or acceleration. |
| Realizability | [`#1859`](https://github.com/moveit/moveit2/issues/1859) | Closed | The `0.1 s` default spacing forces JTC spline fitting that can overshoot. |
| Realizability | [`#3590`](https://github.com/moveit/moveit2/issues/3590) | Open | `move_group` accepts trajectories with collisions despite `PathSimplifier` warnings. |
| Impl debt | [`#3953`](https://github.com/moveit/moveit2/issues/3953) | Open | Joint-bounds indexing bug with mimic joints. Related PR: `#3954`. |
| Impl debt | [`#3746`](https://github.com/moveit/moveit2/issues/3746) | Open | `DEFAULT_TIMESTEP` (s) subtracted from `path_pos` in the switching-point search. Related PR: `#3961`. |
| Impl debt | [`#774`](https://github.com/moveit/moveit2/issues/774) | Open | No multi-DOF joint support. |

</details>

---

## Layer 3 — Why `vegam` *(5 minutes)*

TOTG plus a separate Ruckig post-pass handles geometry, timing and jerk in two disconnected stages. `vegam_moveit` treats them as one problem:

1. **Smooth C² geometry.** `blendedWaypoints` rounds corners with degree-6 C² polynomials. `collinear_tolerance` (default `0.005`) collapses dense, nearly collinear waypoints such as `computeCartesianPath` output. An optional `smoothPath` pass removes curvature dips between blends.
2. **One solver for 2nd and 3rd order.** `TOPPRA3` runs whenever any active joint has `max_jerk`; joints without one are treated as unbounded (±∞). `TOPPRA` runs when no joint has jerk limits. `require_jerk_limits: true` makes jerk limits mandatory for every joint.
3. **A uniform output grid.** vegam solves on a continuous spline. `vegam_moveit` samples it every `sample_period`: `0.004 s` by default for `ros2_control` streaming, or `0.1 s` for TOTG-sized sparse output. Every step, including the last, is the same length.
4. **Validation loop.** Before solving, the blended path is densely sampled using MoveIt's `longest_valid_segment_fraction` metric. Each sample is checked against the planning scene and the path/goal constraints. If an interior collision appears, the blend tolerances are halved and the path is rebuilt. After solving, every emitted sample is checked against velocity, acceleration, jerk and Cartesian-speed limits (with a `1e-6` relative margin), and the timed trajectory is validated against the scene again.

| Property | TOTG (`moveit_core`) | TOTG + Ruckig | `vegam_moveit` |
|---|---|---|---|
| **Algorithm** | Kunz & Stilman (2012) | TOTG + segment-wise Ruckig | TOPP-RA (2nd order) and TOPPRA3 SLP (3rd order) |
| **Blend continuity** | C¹ circular arcs (curvature jumps) | Inherits TOTG's path | C² polynomial, `collinear_tolerance`, optional `smoothPath` |
| **Jerk limits** | No | Post-pass (`#2556`, `#3701`) | Native; partial per-joint configs allowed |
| **Output time grid** | `resample_dt` (default `0.1 s`), shorter final step | Can stretch individual steps | Uniform `sample_period`, including the final step |
| **180° reversals** | Rejected | Rejected | Supported |
| **Collision check and retry** | None | None | Dense pre-solve check, tolerance halving, post-solve check |
| **Emitted-sample limit check** | None | None | Every sample (`1e-6` margin) |
| **Missing limits** | Fails or uses defaults | Angular defaults on prismatic joints (`#3780`, `#3781`) | Explicit error for missing velocity/acceleration limits |
| **Mimic joints** | Indexing bug (`#3953`) | Inherits TOTG | Solved over active joints; mimic limits folded onto the root joint (chained mimics, offsets) |
| **`max_cartesian_speed`** | Separate `LimitMaxCartesianLinkSpeed` adapter | Same | Native `ToolVelocityNorm` constraint |
| **Rest-to-rest endpoints** | Nonzero `qd[0]`, `qdd[0]`, `qdd[end]` (`#3014`) | Inherits TOTG | Zero velocity, plus zero acceleration with TOPPRA3; endpoint noise up to `rest_velocity_tolerance` accepted |
| **Integration points** | `TimeParameterization`, response adapter | Response adapter | `VegamTimeParameterization` (all 3 `computeTimeStamps` overloads) and the `AddVegamTimeParameterization` adapter |
| **Dependencies and license** | In-tree (BSD) | External `ruckig` (MIT) | C++17, Eigen only, MIT / Apache-2.0 |

---

## Layer 4 — Benchmark Deep Dive *(10 minutes)*

### Methodology

All 15 methods × 5 scenarios run in Docker on `ros:jazzy` with MoveIt `2.12.4` and `vegam v0.0.3`. The robot is the unmodified `moveit_resources_panda_moveit_config` model with its `joint_limits.yaml` (`panda_arm`, 7 joints, `max_jerk = 300 rad/s³`). Every method gets its own deep copy of the same raw geometric `RobotTrajectory`.

Two tolerance tiers keep the comparison fair:
- **Tier 1, MoveIt default (`0.1 rad`):**
  - TOTG at `dt=0.1` and at `dt=0.004`, each also followed by `AddRuckigTrajectorySmoothing` at its default `mitigate_overshoot = false`.
  - vegam with `blend=0.1, col=0.05`.
  - vegam with `blend=0.05, col=0.05, smooth=0.05`.
- **Tier 2, tight (`0.01 rad`):**
  - TOTG at `tol=0.01`.
  - vegam with `blend=0.01` and either `col=1e-6` (no waypoint collapsing; the raw baseline) or `col=0.005`.
  - vegam with `blend=0.005, col=0.005, smooth=0.005`.

Metrics:
- **Duration:** final time stamp.
- **Solve:** median of 5 warm runs after 1 warmup (`steady_clock`).
- **Peak Acc % (rep/fd):** reported `qdd`, and finite-difference `Δqd/Δt`, each divided by `acc_scale · max_acceleration`.
- **Jerk:** finite-difference `Δqdd/Δt`, as a peak and as a time-weighted RMS over all joints.
- **Joint / EEF Dev:** maximum deviation of the timed path from the raw polyline.

> [!IMPORTANT]
> **Caveats.**
> - **Deviation budgets.** On dense paths, TOTG caps each circular blend at half the adjacent segment length. With `tol=0.1` on Plan 4 it therefore deviates only `0.0020 rad`. vegam's `collinear_tolerance` uses far more of the budget (`0.05–0.10 rad`), which explains much of the Tier 1 speedup on Plan 4. Tier 2 compares both at equal tight precision.
> - **Nominal budgets.** The tier budgets are nominal. Blend, collinear and smoothing deviations can add up, and nothing in the code enforces a combined bound. Measured deviations are reported in every table.
> - **Solve times.** vegam's solve times include its dense scene validation before and after solving. TOTG and Ruckig perform no scene checks.
> - **The "dense col" column.** It checks collisions on output samples linearly interpolated to ≤ `0.005 rad`. That is not the controller's spline interpolation.

### Scenarios 1 & 2 — Tutorial Plan 6: OMPL around a box (`1.0×`, `0.5×`)

Source: `move_group_interface_tutorial.cpp` (Plan 6). OMPL simplified this path to a 14-waypoint straight chord (raw chord deviation `0.0000 rad`). So the scenario exercises timing only, not blending, and both tiers give identical results.

| Scale | Method | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Start/End \|v\| | Start/End \|a\| | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 1.0× | TOTG (`tol=0.1, dt=0.1`) | 1.729 | 19 | 0.32 | 28.79/100.00 | 2.12e-03 / 2.17e-16 | 2.12 / 2.12 | 100.0% / 100.4% | 42.5 (14%) | 5.6 |
| 1.0× | TOTG (`tol=0.1, dt=0.004`) | 1.729 | 434 | 0.57 | 0.79/4.00 | 2.12e-03 / 2.17e-16 | 2.12 / 2.12 | 100.0% / **110.9%** | **1061.6 (354%)** | 27.8 |
| 1.0× | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 1.756 | 434 | 2.97 | 4.00/28.35 | 2.12e-03 / 2.17e-16 | 2.12 / 2.12 | 100.0% / **110.9%** | **1061.6 (354%)** | 27.5 |
| 1.0× | vegam TOPPRA (`tol=0.1`) | 1.732 | 434 | 2.38 | 4.00/4.00 | 0.00 / 2.87e-15 | 2.12 / 2.12 | 99.6% / 99.6% | 1057.7 (353%) | 27.6 |
| 1.0× | vegam TOPPRA3 (`tol=0.1`) | 1.744 | 437 | 2.52 | 4.00/4.00 | 0.00 / 1.26e-18 | 0.00 / 7.10e-14 | 99.7% / 99.7% | **255.4 (85%)** | **14.3** |
| 0.5× | TOTG (`tol=0.1, dt=0.004`) | 2.483 | 622 | 0.92 | 3.18/4.00 | 1.06e-03 / 1.27e-16 | 1.06 / 1.06 | 100.0% / **112.0%** | 265.4 (88%) | 7.1 |
| 0.5× | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.484 | 622 | 4.44 | 3.24/4.40 | 1.06e-03 / 1.27e-16 | 1.06 / 1.06 | **2145.2% / 2225.0%** | **5428.0 (1809%)** | 167.5 |
| 0.5× | vegam TOPPRA3 (`tol=0.1`) | 2.500 | 626 | 3.23 | 4.00/4.00 | 0.00 / 0.00 | 0.00 / 0.00 | 100.0% / 99.9% | **106.8 (36%)** | **4.9** |

Even on a straight joint-space path, TOTG shows four defects:
- Its velocity profile has kinks: finite-difference acceleration reaches 110.9–112.0% while it reports 100.0%.
- Start velocity and endpoint accelerations are nonzero (`#3014`).
- Peak jerk at 1.0× is 354% of the limit.
- Adding Ruckig leaves the interior spike in place and stretches the last step to `28.35 ms` (at 0.5× it blows up to `2225.0%` FD acceleration and `1809%` jerk).

vegam TOPPRA3 is 0.9% slower here, the cost of ramping jerk in and out, with about half the RMS jerk.

![MoveIt 2 Tutorial Plan 6 Profiles](results/plan6_ompl_profiles.png)

### Scenario 3 — Tutorial Plan 4: Cartesian triangle (77 waypoints, 100% fraction)

Source: `move_group_interface_tutorial.cpp` (Plan 4) with `eef_step = 0.01 m`. Raw chord deviation is `0.3879 rad`.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | TOTG (`tol=0.1, dt=0.1`) | 2.318 | 2.15 | 17.88/100.00 | 100.2% / 100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) | 2.318 | 2.69 | 1.88/4.00 | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.362 | 5.42 | 4.00/46.08 | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| 0.1 | vegam TOPPRA (`tol=0.1, col=0.05`) | 1.964 | 3.85 | 4.00/4.00 | 99.6% / 99.6% | 2086.9 (696%) | 65.0 | 0.0516 | 25.98 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **1.976** | 4.53 | 4.00/4.00 | 99.7% / 99.7% | **288.8 (96%)** | **28.4** | 0.0516 | 26.13 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **1.672** | 14.35 | 4.00/4.00 | 99.7% / 99.7% | **297.5 (99%)** | **31.4** | 0.0954 | 44.46 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) | 2.318 | 2.69 | 1.88/4.00 | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 2.362 | 5.35 | 4.00/46.08 | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| 0.01 | vegam TOPPRA (`tol=0.01, col=1e-6`) | 2.364 | 5.38 | 4.00/4.00 | 100.0% / 100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=1e-6`) | 2.528 | 20.14 | 4.00/4.00 | 99.6% / 99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 |
| 0.01 | vegam TOPPRA (`tol=0.01, col=0.005`) | 2.248 | 4.02 | 4.00/4.00 | 100.0% / 100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=0.005`) | **2.252** | **8.55** | 4.00/4.00 | 99.9% / 99.9% | **298.3 (99%)** | **32.4** | 0.0081 | 4.39 |
| 0.01 | vegam TOPPRA (`tol=0.01, smooth=0.005`) | 2.196 | 13.57 | 4.00/4.00 | 99.7% / 99.7% | 991.7 (331%) | 48.2 | 0.0094 | 5.88 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 2.332 | 29.71 | 4.00/4.00 | 99.8% / 99.7% | **297.5 (99%)** | 37.4 | 0.0092 | 5.65 |

![Plan 4 Cartesian Triangle — Comparing Both Tolerance Tiers](results/plan4_cartesian_profiles.png)

#### Why dense Cartesian paths need `collinear_tolerance`

`computeCartesianPath` samples each straight Cartesian leg as a joint-space arc. Waypoints are about `0.033 rad` apart and bend `1.4°–1.9°` at each one.

- **No collapsing (`col=1e-6`).** `blendedWaypoints` keeps all of those tiny corners and inserts back-to-back C² blends (92 segments), each forcing q″(s) = 0 at both ends. The result is a **~60 Hz curvature washboard**.
- **`col=0.005`.** Collapsing the tiny bends reduces this to 14 segments. TOPPRA3 RMS jerk drops from `61.9` to `32.4`, duration from `2.528 s` to `2.252 s`, and solve time from `20.14 ms` to `8.55 ms`, at a cost of `4.39 mm` EEF deviation.
- **Adding `smoothPath`.** This removes the sawtooth even for 2nd-order TOPPRA: RMS jerk goes from `142.5` to `48.2`.

This finding is why `vegam_moveit`'s default `collinear_tolerance` changed from `1e-6` to `0.005`. The aggressive `col=0.05` setting trades `26–44 mm` of EEF deviation for speed.

![Plan 4 TOPPRA3 Before vs After Smoothing](results/plan4_smoothing_toppra3.png)

![Plan 4 TOPPRA 2nd-Order Before vs After Smoothing](results/plan4_smoothing_toppra.png)

### Scenario 4 — OMPL RRTConnect around a central pillar (36 waypoints, `1.2213 rad` chord deviation)

Source: `vegam_moveit/demo/plan_demo.py`, moving from `LEFT` to `RIGHT` around a `0.12 × 0.12 × 0.90 m` pillar at `(0.55, 0.0, 0.45)`. A clearance box inflated by 1 cm was used only to choose a non-grazing OMPL path (up to 15 seeds). All parameterizers and evaluators then ran on the unmodified scene.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | TOTG (`tol=0.1, dt=0.1`) | 2.980 | 1.26 | 79.86/100.00 | 100.0% / 100.8% | 43.6 (15%) | 8.5 | 0.0088 | 0.67 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) | 2.980 | 1.74 | 3.86/4.00 | 100.3% / **118.9%** | **1450.9 (484%)** | 45.3 | 0.0168 | 1.09 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 3.022 | 6.32 | 4.00/45.77 | **1462.5% / 1462.5%** | **11045.7 (3682%)** | **331.7** | 0.0168 | 1.09 |
| 0.1 | vegam TOPPRA (`tol=0.1, col=0.05`) | 2.884 | 3.84 | 4.00/4.00 | 99.9% / 99.9% | 790.9 (264%) | 30.3 | 0.0738 | 11.54 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **2.896** | 3.89 | 4.00/4.00 | 99.9% / 99.9% | **270.6 (90%)** | **15.0** | 0.0738 | 11.47 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **2.880** | 15.14 | 4.00/4.00 | 99.9% / 99.8% | **298.2 (99%)** | 18.5 | 0.0738 | 33.57 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) | 2.999 | 1.63 | 3.33/4.00 | 100.0% / **118.9%** | **1433.1 (478%)** | 45.1 | 0.0043 | 0.19 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 3.042 | 6.23 | 4.00/45.94 | **1462.5% / 1462.5%** | **11045.7 (3682%)** | **330.6** | 0.0043 | 0.19 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=0.005`) | 3.016 | 4.28 | 4.00/4.00 | 99.8% / 99.8% | **270.3 (90%)** | **13.5** | 0.0074 | 0.36 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 3.012 | 16.97 | 4.00/4.00 | 99.8% / 99.7% | **297.7 (99%)** | 19.7 | 0.0090 | 4.52 |

At the `0.1 rad` budget, vegam TOPPRA3 is 3% faster than TOTG with 2.4×–3.0× lower RMS jerk. TOTG + Ruckig blows up to 1,462.5% acceleration and 3,682% jerk, with a `46 ms` interior gap, in both tiers. At `0.01 rad`, vegam is 0.6% slower than TOTG with 3.3× lower RMS jerk.

![OMPL Pillar Avoidance Profiles (0.1 rad default tier)](results/ompl_pillar_profiles.png)

### Scenario 5 — 180° joint reversal (11 waypoints, `0.5 rad` excursion)

- **All six TOTG and TOTG + Ruckig configurations:** `computeTimeStamps` returns `false`. TOTG cannot build a path through a 180° turn (`#2600`).
- **vegam TOPPRA3 (`tol=0.1, col=0.05`):** `1.324 s`, 99.9% acc, `298.1 rad/s³` (99%) peak jerk, `21.5` RMS jerk.
- **vegam TOPPRA3 (`tol=0.01, col=0.005`):** `1.464 s`, 99.9% acc, `291.1 rad/s³` (97%) peak jerk, `20.4` RMS jerk.

### Additional notes
- **Why TOTG at `dt=0.1` looks smooth.** Finite differences over 100 ms (25× coarser than a 250 Hz controller) alias the acceleration kinks down to `10.6–68.1 rad/s³`. At 4 ms the real spikes appear: `1061.6–1450.9 rad/s³`. This is consistent with the vibration reported in `#3694`.
- **`mitigate_overshoot = true` (not part of the reproducible set).** In a separate diagnostic run, Ruckig with `mitigate_overshoot = true` repeatedly stretched only the failing segment by `1.1^n`, up to 54.8× its original `dt`. It logged an error and still returned `true`.

---

## Layer 5 — Adoption Plan

### Already delivered in `vegam` + `vegam_moveit`

- **Limits and scaling.**
  - Joint velocity and acceleration limits with MoveIt's scaling semantics: `0` means full scale, and values outside `[0, 1]` are rejected.
  - Native jerk limits via TOPPRA3, with automatic TOPPRA fallback. Partial per-joint jerk configs are accepted unless `require_jerk_limits` is set.
- **Path quality.**
  - C² corner blends, `collinear_tolerance` (default `0.005`, tuned for dense Cartesian paths) and optional `smoothPath`.
  - A uniform output grid (`0.004 s` controller rate or a coarse `0.1 s`), including the final step.
  - Zero rest-to-rest endpoint velocities, plus zero accelerations with TOPPRA3 (`#3014`). Endpoint noise up to `rest_velocity_tolerance` (default `1e-3`) is accepted.
  - 180° reversals (`#2600`) and continuous-joint unwinding, without mutating the input trajectory.
- **Joint and request support.**
  - Mimic joints, including chained mimics and offsets: the solve runs over active joints, mimic limits are folded onto the root joint, and mimic states are written to the output. This avoids `#3953`.
  - Native `max_cartesian_speed` / `cartesian_speed_limited_link` via `ToolVelocityNorm`.
- **Validation.** Dense collision checking before the solve that matches OMPL's `longest_valid_segment_fraction`, `max_solution_segment_length` and `minimum_waypoint_count`. Tolerance-halving retries, and limit and scene checks on every emitted sample (`#3849`).
- **Integration.** The `trajectory_processing::TimeParameterization` subclass (`VegamTimeParameterization`, all three `computeTimeStamps` overloads) and the `AddVegamTimeParameterization` response adapter, for `computeCartesianPath`, MTC and direct C++ callers.

### Stage 1 — Remaining before an experimental upstream PR

1. **Release `vegam` and `vegam_moveit` into `rosdistro`** (Rolling, Kilted, Jazzy) via bloom. `scripts/build_debs.sh` already builds `.deb` packages.
2. **Multi-robot CI and a fuzz suite.** Go beyond the Panda scenarios to cover prismatic joints, continuous joints wrapping across ±π, mixed revolute/prismatic groups, mimic-heavy grippers, tiny 2-waypoint moves, 500-waypoint Cartesian curves and tight-clearance scenes. The goal is to characterize TOPPRA3 SLP convergence and find failure modes.
3. **Configuration presets in the docs.** Recommended OMPL and Cartesian `blend`/`collinear`/`smooth` settings, and their deviation trade-offs.

### Stage 2 — Criteria to graduate from experimental to default (replacing TOTG)

1. **Adaptive sparse output (`vegam_moveit`).** An optional sampler with a bounded Hermite interpolation error (roughly 20–60 waypoints at sub-milliradian fidelity), for industrial drivers, DDS over Wi-Fi and MTC pipelines that prefer compact trajectories.
2. **A combined deviation bound.** Enforce, or at least report, the total blend + collinear + smoothing deviation against a single user-facing tolerance.
3. **Community and hardware mileage.** Real-robot feedback from the opt-in adapter across UR, Franka, KUKA and ABB arms, on both `ros2_control` and industrial drivers.

### Stage 3 — Beyond TOTG (not blockers)

TOTG supports none of these today:
1. **Nonzero start/end velocities.** Boundary path velocities in `vegam::PlanOptions`, plus a tangent-aligned lead-in, for online replanning and MoveIt Servo handoffs (`#3535`, PR `#3460`).
2. **Multi-DOF joints.** Planar joints in `vegam_moveit`; floating SE(3) via a manifold `GeometricPath` (`#774`).
3. **Cartesian tool acceleration and jerk limits** (`ToolAccelerationNorm`, `ToolJerkNorm`). Already in core `vegam`.
4. **Joint torque and torque-rate limits** (`JointTorque`, `JointTorqueRate`) via KDL/Pinocchio inverse dynamics. Already in core `vegam`.
5. **Asymmetric or path-varying limits, and exact target-duration synchronization.** Already in core `vegam`.
6. **Auto-tuned `collinear_tolerance` / `smoothPath`** that adapts to dense Cartesian vs. sparse OMPL paths.

### Rollout
1. **Phase 1:** rosdistro release and an experimental opt-in PR alongside TOTG.
2. **Phase 2:** community soak, adaptive sparse output, and TOPPRA3 convergence tracking across diverse URDFs.
3. **Phase 3:** reassess making vegam the default instead of TOTG + Ruckig once Stage 2 is complete.

---

## Appendix — Reproducing

You need Docker (Apple Silicon or x86_64) and `git`:

```bash
git clone https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./comparison/run.sh
```

The script does the following:
1. Fetches `vegam v0.0.3`.
2. Builds `vegam`, `vegam_moveit` and the standalone `vegam_moveit_comparison` package on `ros:jazzy`.
3. Runs all 15 methods × 5 scenarios offline (`--network none`).
4. Writes the results to `comparison/results/`:
   - Full tables: [`results/summary.md`](results/summary.md)
   - Raw trajectories, timestamps, derivatives and metadata: [`results/results.json`](results/results.json)

The Dockerfile installs the current `ros-jazzy-moveit` packages. The published numbers were generated with MoveIt `2.12.4`, so later runs may differ slightly. For environment overrides (`VEGAM_REF`, `VEGAM_SRC`, `OMPL_SEED`, `SAMPLE_PERIOD`, `BLEND_TOLERANCE`), see [`README.md`](README.md).
