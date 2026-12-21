# Proposal: `vegam` as an Experimental Time Parameterizer in MoveIt 2

> **How to read this document.** Five layers, from a one-minute summary to the full benchmark and a staged adoption plan. Layers 1–3 give the problem and the solution. Layer 4 has the evidence. Layer 5 is the ask: what is already done, what remains before an experimental upstream PR, and what remains before `vegam` could replace TOTG as the default.

---

## Layer 1 — Executive Summary *(1 minute)*

MoveIt 2 ships one built-in time parameterizer: Kunz & Stilman's 2012 **TOTG**. It does not enforce jerk limits, and it does not check the samples it actually emits against the kinematic limits. The documented jerk workaround is to chain `AddRuckigTrajectorySmoothing` after TOTG. That chain leaves interior jerk spikes untouched, and in our benchmark it breaks an ordinary OMPL path.

[**vegam**](https://github.com/hashb/vegam) is a C++17 time-optimal path parameterization library that depends only on Eigen and is dual-licensed MIT / Apache-2.0. It is integrated through [`vegam_moveit`](https://github.com/hashb/vegam_moveit) and offers 2nd-order (`TOPPRA`) and native jerk-limited 3rd-order (`TOPPRA3`) parameterization. We propose it as an **opt-in experimental parameterizer** alongside TOTG, with no change for existing TOTG users.

### Headline scorecard (MoveIt 2 default `0.1 rad` budget, Panda, Jazzy, MoveIt `2.12.4`)

| Scenario | TOTG (`tol=0.1, dt=0.004`) | TOTG + Ruckig (default adapter) | `vegam TOPPRA3` (`tol=0.1, col=0.05`) | `vegam TOPPRA3` (`tol=0.1, smooth=0.05`) |
|---|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.730 s` · **114.1%** FD acc · **354%** jerk | `1.758 s` · **114.1%** FD acc · **354%** jerk | `1.744 s` · 99.9% acc · 85% jerk | `1.744 s` · 99.9% acc · 85% jerk |
| **Plan 6: OMPL (0.5×)** | `2.486 s` · **123.1%** FD acc · 88% jerk | `2.499 s` · **123.1%** FD acc · 88% jerk | `2.504 s` · 99.8% acc · 36% jerk | `2.504 s` · 99.8% acc · 36% jerk |
| **Plan 4: Cartesian triangle** | `2.318 s` · **119.2%** FD acc · **438%** jerk | `2.362 s` · **119.2%** FD acc · **438%** jerk | **`1.976 s` (−15%)** · 99.8% acc · 95% jerk | **`1.672 s` (−28%)** · 99.8% acc · 99% jerk |
| **OMPL pillar (34 wps)** | `3.457 s` · **114.3%** FD acc · **566%** jerk | `3.503 s` · **2391.8%** FD acc · **6381%** jerk | **`3.072 s` (−11%)** · 99.8% acc · 91% jerk | **`3.024 s` (−13%)** · 99.7% acc · 93% jerk |
| **180° reversal (cf. `#2600`)** | **FAIL** | **FAIL** | `1.324 s` · 99.8% acc · 99% jerk | `1.324 s` · 99.8% acc · 99% jerk |

Percentages are peaks relative to the scaled joint limits. "FD" means the value was recomputed by finite differences from the emitted velocities, not taken from what the parameterizer reports.

![MoveIt 2 Default Tolerance (0.1 rad) Comparison Summary](results/summary_comparison.png)

### Bottom line
- **Within limits on every emitted sample.** Every `vegam TOPPRA3` run stays at or below 100.0% reported / 99.9% FD of every velocity, acceleration and jerk limit. Start/end velocity and acceleration are zero to within `1e-11`, on a uniform `4.00 ms` grid.
- **Duration: comparable or better.** On paths with corners, vegam is faster: Plan 4 is 15–28% faster and the pillar path 11–13% faster. On Plan 6, a straight-line path, it is 0.8% slower because it ramps jerk in and out. It is the only method that handles the 180° reversal. At the tight `0.01 rad` budget with the default `collinear_tolerance`, durations are within −5.5% to +0.9% of TOTG.
- **Much smoother.** RMS jerk is 1.5×–4.6× lower than TOTG in every scenario and tier (1.9×–4.6× at 1.0× scale) when `collinear_tolerance ≥ 0.005` (the default). The `col=1e-6` raw baseline on Plan 4 shows what happens without it: only 1.2× lower RMS jerk and 9.6% slower.
- **Low-risk ask.** An opt-in plugin with no breaking changes, and a path to the default gated on real-robot evidence (Layer 5).
- **Reproduce with one command** (Docker, offline run on `ros:jazzy`): `./comparison/run.sh`

---

## Layer 2 — The Problem in MoveIt 2 Today *(3 minutes)*

MoveIt 2's own `time_parameterization_tutorial.rst` says two things: TOTG is the only time-parameterization algorithm, and none of the parameterizers enforce jerk limits. An audit of `moveit/moveit2` (December 2026) groups the recurring problems into four classes:

1. **Limit violations, numerical blowups and endpoint regressions.** TOTG has three problems here:
   - It emits extreme accelerations when the backward and forward integration curves splice at almost the same point.
   - On Jazzy it returns nonzero endpoint velocities and accelerations, which breaks trajectory concatenation.
   - It rejects 180° reversals outright.
2. **No native jerk limits, and a fragile Ruckig post-pass.** Real robots vibrate while decelerating. `AddRuckigTrajectorySmoothing` leaves interior jerk spikes in place and can produce uneven timesteps. In our benchmark it spikes to **2,391.8% FD acceleration** (**2,142.0%** reported) and **6,381% jerk** on a 34-waypoint OMPL path (**1,253.9% acceleration** / **3,606% jerk** at the tight `0.01 rad` tier).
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

All 15 methods × 5 scenarios run in Docker on `ros:jazzy` with MoveIt `2.12.4` and `vegam v0.0.4`. The robot is the unmodified `moveit_resources_panda_moveit_config` model with its `joint_limits.yaml` (`panda_arm`, 7 joints, `max_jerk = 300 rad/s³`). Every method gets its own deep copy of the same raw geometric `RobotTrajectory`.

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
| 1.0× | TOTG (`tol=0.1, dt=0.1`) | 1.730 | 19 | 0.30 | 30.39/100.00 | 2.12e-03 / 1.85e-16 | 2.12 / 2.12 | 100.0% / 100.6% | 42.5 (14%) | 5.5 |
| 1.0× | TOTG (`tol=0.1, dt=0.004`) | 1.730 | 434 | 0.54 | 2.39/4.00 | 2.12e-03 / 1.85e-16 | 2.12 / 2.12 | 100.0% / **114.1%** | **1061.7 (354%)** | 27.7 |
| 1.0× | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 1.758 | 434 | 2.95 | 4.00/30.06 | 2.12e-03 / 1.85e-16 | 2.12 / 2.12 | 100.0% / **114.1%** | **1061.7 (354%)** | 27.5 |
| 1.0× | vegam TOPPRA (`tol=0.1`) | 1.732 | 434 | 2.30 | 4.00/4.00 | 0.00 / 1.20e-15 | 2.12 / 2.12 | 99.8% / 99.8% | 1059.7 (353%) | 27.7 |
| 1.0× | vegam TOPPRA3 (`tol=0.1`) | 1.744 | 437 | 2.49 | 4.00/4.00 | 0.00 / 0.00 | 0.00 / 0.00 | 99.9% / 99.9% | **256.0 (85%)** | **14.3** |
| 0.5× | TOTG (`tol=0.1, dt=0.004`) | 2.486 | 623 | 0.86 | 1.90/4.00 | 1.06e-03 / 1.43e-16 | 1.06 / 1.06 | 100.0% / **123.1%** | 265.4 (88%) | 7.1 |
| 0.5× | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.499 | 623 | 4.39 | 4.00/14.73 | 1.06e-03 / 1.43e-16 | 1.06 / 1.06 | 100.0% / **123.1%** | 265.4 (88%) | 7.1 |
| 0.5× | vegam TOPPRA3 (`tol=0.1`) | 2.504 | 627 | 3.25 | 4.00/4.00 | 0.00 / 0.00 | 0.00 / 0.00 | 99.9% / 99.8% | **106.5 (36%)** | **4.8** |

Even on a straight joint-space path, TOTG shows four defects:
- Its velocity profile has kinks: finite-difference acceleration reaches 114.1–123.1% while it reports 100.0%.
- Start velocity and endpoint accelerations are nonzero (`#3014`).
- Peak jerk at 1.0× is 354% of the limit.
- Adding Ruckig leaves the interior spike in place and stretches the last step to `30.06 ms` (at 0.5×, `14.73 ms`).

vegam TOPPRA3 is 0.8% slower here, the cost of ramping jerk in and out, with about half the RMS jerk.

![MoveIt 2 Tutorial Plan 6 Profiles](results/plan6_ompl_profiles.png)

### Scenario 3 — Tutorial Plan 4: Cartesian triangle (77 waypoints, 100% fraction)

Source: `move_group_interface_tutorial.cpp` (Plan 4) with `eef_step = 0.01 m`. Raw chord deviation is `0.3879 rad`.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | TOTG (`tol=0.1, dt=0.1`) | 2.318 | 2.10 | 17.88/100.00 | 100.2% / 100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) | 2.318 | 2.47 | 1.88/4.00 | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.362 | 5.18 | 4.00/46.08 | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| 0.1 | vegam TOPPRA (`tol=0.1, col=0.05`) | 1.964 | 3.88 | 4.00/4.00 | 99.6% / 99.6% | 2128.9 (710%) | 66.9 | 0.0516 | 25.99 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **1.976** | 3.98 | 4.00/4.00 | 99.8% / 99.8% | **285.5 (95%)** | **27.3** | 0.0518 | 26.09 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **1.672** | 9.36 | 4.00/4.00 | 99.8% / 99.8% | **297.6 (99%)** | **30.4** | 0.0955 | 44.43 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) | 2.318 | 2.50 | 1.88/4.00 | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 2.362 | 5.27 | 4.00/46.08 | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| 0.01 | vegam TOPPRA (`tol=0.01, col=1e-6`) | 2.376 | 5.65 | 4.00/4.00 | 99.8% / 99.8% | 742.1 (247%) | 95.2 | 0.0014 | 0.75 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=1e-6`) | 2.540 | 19.84 | 4.00/4.00 | 99.6% / 99.6% | 297.2 (99%) | 58.7 | 0.0013 | 0.77 |
| 0.01 | vegam TOPPRA (`tol=0.01, col=0.005`) | 2.252 | 4.11 | 4.00/4.00 | 99.7% / 99.7% | 1929.4 (643%) | 81.1 | 0.0081 | 4.52 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=0.005`) | **2.260** | **4.95** | 4.00/4.00 | 99.6% / 99.6% | **296.9 (99%)** | **30.2** | 0.0082 | 4.50 |
| 0.01 | vegam TOPPRA (`tol=0.01, smooth=0.005`) | 2.200 | 13.58 | 4.00/4.00 | 99.8% / 99.8% | 1343.7 (448%) | 51.4 | 0.0092 | 5.67 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 2.340 | 25.72 | 4.00/4.00 | 99.9% / 99.9% | **298.3 (99%)** | 36.6 | 0.0091 | 5.69 |

![Plan 4 Cartesian Triangle — Comparing Both Tolerance Tiers](results/plan4_cartesian_profiles.png)

#### Why dense Cartesian paths need `collinear_tolerance`

`computeCartesianPath` samples each straight Cartesian leg as a joint-space arc. Waypoints are about `0.033 rad` apart and bend `1.4°–1.9°` at each one.

- **No collapsing (`col=1e-6`).** `blendedWaypoints` keeps all of those tiny corners and inserts back-to-back C² blends (92 segments), each forcing q″(s) = 0 at both ends. The result is a **~60 Hz curvature washboard**.
- **`col=0.005`.** Collapsing the tiny bends reduces this to 14 segments. TOPPRA3 RMS jerk drops from `58.7` to `30.2`, duration from `2.540 s` to `2.260 s`, and solve time from `19.84 ms` to `4.95 ms`, at a cost of `4.50 mm` EEF deviation.
- **Adding `smoothPath`.** This removes the sawtooth even for 2nd-order TOPPRA: RMS jerk goes from `95.2` to `51.4`.

This finding is why `vegam_moveit`'s default `collinear_tolerance` changed from `1e-6` to `0.005`. The aggressive `col=0.05` setting trades `26–44 mm` of EEF deviation for speed.

![Plan 4 TOPPRA3 Before vs After Smoothing](results/plan4_smoothing_toppra3.png)

![Plan 4 TOPPRA 2nd-Order Before vs After Smoothing](results/plan4_smoothing_toppra.png)

### Scenario 4 — OMPL RRTConnect around a central pillar (34 waypoints, `1.0426 rad` chord deviation)

Source: `vegam_moveit/demo/plan_demo.py`, moving from `LEFT` to `RIGHT` around a `0.12 × 0.12 × 0.90 m` pillar at `(0.55, 0.0, 0.45)`. A clearance box inflated by 1 cm was used only to choose a non-grazing OMPL path (up to 15 seeds). All parameterizers and evaluators then ran on the unmodified scene.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | TOTG (`tol=0.1, dt=0.1`) | 3.457 | 1.53 | 57.46/100.00 | 100.0% / 100.4% | 67.9 (23%) | 10.2 | 0.0082 | 1.51 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) | 3.457 | 2.16 | 1.46/4.00 | 100.1% / **114.3%** | **1697.7 (566%)** | 52.9 | 0.0143 | 3.17 |
| 0.1 | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 3.503 | 7.43 | 4.00/46.20 | **2142.0% / 2391.8%** | **19143.9 (6381%)** | **375.0** | 0.0143 | 3.17 |
| 0.1 | vegam TOPPRA (`tol=0.1, col=0.05`) | 3.056 | 4.38 | 4.00/4.00 | 99.8% / 99.8% | 894.0 (298%) | 24.5 | 0.0685 | 50.59 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **3.072** | 4.14 | 4.00/4.00 | 99.8% / 99.8% | **271.8 (91%)** | **11.5** | 0.0686 | 50.69 |
| 0.1 | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **3.024** | 9.84 | 4.00/4.00 | 99.8% / 99.7% | **279.9 (93%)** | **12.9** | 0.0714 | 46.77 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) | 3.485 | 1.96 | 0.61/4.00 | 100.0% / **114.3%** | **1697.7 (566%)** | 52.1 | 0.0037 | 3.27 |
| 0.01 | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 3.530 | 7.17 | 4.00/45.29 | **1253.9% / 1253.9%** | **10818.3 (3606%)** | **228.3** | 0.0037 | 3.27 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, col=0.005`) | 3.316 | 4.99 | 4.00/4.00 | 99.9% / 99.9% | **272.1 (91%)** | **14.5** | 0.0103 | 10.09 |
| 0.01 | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 3.292 | 12.44 | 4.00/4.00 | 99.9% / 99.9% | **298.2 (99%)** | 17.1 | 0.0104 | 11.51 |

At the `0.1 rad` budget, vegam TOPPRA3 is 11%–13% faster than TOTG with 4.1×–4.6× lower RMS jerk. TOTG + Ruckig blows up to 2,391.8% FD acceleration / 6,381% jerk at `0.1 rad` (and 1,253.9% acceleration / 3,606% jerk at `0.01 rad`), with a `45–46 ms` interior gap. At `0.01 rad`, vegam is 4.8%–5.5% faster than TOTG with 3.0×–3.6× lower RMS jerk.

![OMPL Pillar Avoidance Profiles (0.1 rad default tier)](results/ompl_pillar_profiles.png)

### Scenario 5 — 180° joint reversal (11 waypoints, `0.5 rad` excursion)

- **All six TOTG and TOTG + Ruckig configurations:** `computeTimeStamps` returns `false`. TOTG cannot build a path through a 180° turn (`#2600`).
- **vegam TOPPRA3 (`tol=0.1, col=0.05`):** `1.324 s`, 99.8% acc, `297.8 rad/s³` (99%) peak jerk, `23.2` RMS jerk.
- **vegam TOPPRA3 (`tol=0.01, col=0.005`):** `1.464 s`, 99.9% acc, `291.1 rad/s³` (97%) peak jerk, `20.4` RMS jerk.

### Additional notes
- **Why TOTG at `dt=0.1` looks smooth.** Finite differences over 100 ms (25× coarser than a 250 Hz controller) alias the acceleration kinks down to `10.6–68.1 rad/s³`. At 4 ms the real spikes appear: `1061.7–1697.7 rad/s³`. This is consistent with the vibration reported in `#3694`.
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
1. Fetches `vegam v0.0.4`.
2. Builds `vegam`, `vegam_moveit` and the standalone `vegam_moveit_comparison` package on `ros:jazzy`.
3. Runs all 15 methods × 5 scenarios offline (`--network none`).
4. Writes the results to `comparison/results/`:
   - Full tables: [`results/summary.md`](results/summary.md)
   - Raw trajectories, timestamps, derivatives and metadata: [`results/results.json`](results/results.json)

The Dockerfile installs the current `ros-jazzy-moveit` packages. The published numbers were generated with MoveIt `2.12.4`, so later runs may differ slightly. For environment overrides (`VEGAM_REF`, `VEGAM_SRC`, `OMPL_SEED`, `SAMPLE_PERIOD`, `BLEND_TOLERANCE`), see [`README.md`](README.md).
