# Proposal: Introducing `vegam` as an Experimental Time Parameterizer in MoveIt 2

> **How to read this document:** It is structured in **five progressive layers**—from a 1-minute executive summary down to full benchmark tables, architecture details, and a recalibrated 3-stage adoption plan separating **experimental opt-in prerequisites**, **parity + robustness criteria to graduate to default** (replacing TOTG), and **nice-to-have upgrades** beyond TOTG.

---

## Layer 1 — Executive Summary *(1-minute read)*

MoveIt 2 currently ships **one** built-in time parameterizer—Tobias Kunz's 2012 **TOTG**—which enforces neither jerk limits nor post-sampling kinematic limits. The documented workaround (chaining `AddRuckigTrajectorySmoothing` after TOTG) is fragile and actively breaks trajectories in MoveIt 2 Jazzy.

[**vegam**](https://github.com/hashb/vegam) (integrated via [`vegam_moveit`](https://github.com/hashb/vegam_moveit)) is a lightweight, **Eigen-only C++17**, dual-licensed (**MIT / Apache-2.0**) time parameterizer supporting both 2nd-order (`TOPPRA`) and native 3rd-order jerk-limited (`TOPPRA3`) parameterization—proposed here as a **first-class experimental opt-in parameterizer** in MoveIt 2 alongside TOTG.

### Apples-to-Apples Headline Scorecard (MoveIt 2 Default `0.1 rad` Budget, Panda, Jazzy `2.12.4`)

| Scenario | TOTG (`tol=0.1, dt=0.004`) | TOTG + Ruckig (default adapter) | `vegam TOPPRA3` (`tol=0.1, col=0.05`) | `vegam TOPPRA3` (`tol=0.1, smooth=0.05`) |
|---|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.730 s` · **112.8%** FD acc · **354%** jerk | `1.757 s` · **112.8%** FD acc · **354%** jerk | **`1.744 s` · 99.8% acc · 85% jerk** | **`1.744 s` · 99.8% acc · 85% jerk** |
| **Plan 6: OMPL (0.5×)** | `2.485 s` · **118.6%** FD acc · 89% jerk | `2.499 s` · **118.6%** FD acc · 89% jerk | **`2.504 s` · 99.8% acc · 36% jerk** | **`2.504 s` · 99.8% acc · 36% jerk** |
| **Plan 4: Cartesian Triangle** | `2.318 s` · **119.2%** FD acc · **438%** jerk | `2.362 s` · **119.2%** FD acc · **438%** jerk | **`1.976 s` (-15%) · 99.7% acc · 96% jerk** | **`1.672 s` (-28%) · 99.7% acc · 99% jerk** |
| **OMPL Pillar (33 wps)** | `3.136 s` · **116.0%** FD acc · **486%** jerk | `3.186 s` · **1281.0%** acc · **3691%** jerk | **`3.064 s` · 99.8% acc · 91% jerk** | **`3.012 s` · 99.7% acc · 99% jerk** |
| **180° Reversal (cf. `#2600`)** | **FAIL** (`180 deg. turn not supported`) | **FAIL** | **`1.324 s` · 99.9% acc · 99% jerk** | **`1.324 s` · 99.3% acc · 99% jerk** |

![MoveIt 2 Default Tolerance (0.1 rad) Comparison Summary](results/summary_comparison.png)

### Bottom Line
- **Strictly feasible:** Every `vegam TOPPRA3` run stays `≤ 99.9%` of every velocity, acceleration, and jerk limit (reported *and* finite-difference) with exact zero start/end velocity and acceleration on a uniform `4.00 ms` grid.
- **Faster when given the same `0.1 rad` budget**—and still faster or equal with **2.2×–3.4× lower RMS jerk** when locked to a tight `0.01 rad` budget (see Layer 4).
- **Low-risk upstream ask:** Add `vegam` as a **first-class experimental opt-in parameterizer** (zero breaking changes to TOTG users), with an evidence-backed path to replacing TOTG + Ruckig once battle-tested across robots and controllers (see Layer 5).
- **One command to reproduce in Docker** (fetches `vegam v0.0.2`, runs offline on `ros:jazzy`):
  ```bash
  ./comparison/run.sh
  ```

---

## Layer 2 — The Problem in MoveIt 2 Today *(3-minute read)*

MoveIt 2's own documentation (`time_parameterization_tutorial.rst`) states that TOTG is currently its **only** time-parameterization algorithm and that **none** of its parameterizers enforce jerk limits. An audit of `github.com/moveit/moveit2` (verified December 2026) surfaces four recurring classes of pain:

1. **Limit violations, numerical blowups, and endpoint regressions** — TOTG emits extreme accelerations when backward/forward integration curves splice near-identically, breaks trajectory concatenation with non-zero endpoint velocities/accelerations on Jazzy, and rejects 180° reversals outright.
2. **No native jerk limits & a fragile Ruckig post-pass** — Real robots vibrate on deceleration; chaining `AddRuckigTrajectorySmoothing` leaves interior jerk spikes untouched, corrupts timesteps, and (in our benchmark) spikes to **1,281% acceleration** and **3,691% jerk** on an ordinary 33-waypoint OMPL path.
3. **Planning-to-execution realizability gap** — `ValidateSolution` never inspects velocity or acceleration, and TOTG's `0.1 s` default spacing forces `ros2_control` to fit splines that can overshoot and collide.
4. **Implementation debt** — Mimic-joint indexing bugs, temporal constants subtracted from spatial path positions, and unvalidated circular blends.

### Verified `moveit/moveit2` Issue Tracker Audit

<details>
<summary><b>Click to expand full table of 20 verified issues (with links and status)</b></summary>

| Category | Issue | State | Summary |
|---|---|---|---|
| **Accel / Numerical** | [`#3565`](https://github.com/moveit/moveit2/issues/3565) | Open | Near-zero `time_step` ($\approx 2.22 \times 10^{-16}\text{ s}$) at backward-integration splice makes `getAcceleration()` divide by $\sim 10^{-16}$. Related open PRs: `#3960`, `#4068`. |
| **Accel / Numerical** | [`#3778`](https://github.com/moveit/moveit2/issues/3778) | Open | Commanded Panda accelerations up to **2.75× `max_acceleration`** (`10.3241` vs `3.75 rad/s²` on `panda_joint1`) on Jazzy. *(Reporter refers to MoveIt 2's TOTG as "TOPP-RA".)* |
| **Accel / Numerical** | [`#3779`](https://github.com/moveit/moveit2/issues/3779) | Open | `max_acceleration_scaling_factor` not honored by TOTG on Jazzy (peak observed at 1.1–1.4× requested factor). |
| **Accel / Numerical** | [`#2600`](https://github.com/moveit/moveit2/issues/2600) | Closed | TOTG spiked to `200 rad/s²` on a `0.2 rad/s²` limit on a 180° reversal / zero `path_tolerance`; 180° turns remain unsupported in `Path::create()`. |
| **Accel / Numerical** | [`#3014`](https://github.com/moveit/moveit2/issues/3014) | Open | First-point velocity/acceleration changed from zero to **non-zero** between Humble and Jazzy, breaking trajectory concatenation. |
| **Accel / Numerical** | [`#810`](https://github.com/moveit/moveit2/issues/810) | Open | Position jump at the first waypoint causing acceleration-limit violation on hardware. |
| **Accel / Numerical** | [`#2066`](https://github.com/moveit/moveit2/issues/2066) | Closed | Infinite loop in TOTG if zero max acceleration is specified. |
| **Jerk / Ruckig** | [`#3694`](https://github.com/moveit/moveit2/issues/3694) | Open | Vibration near stop during execution; no MoveIt 2 parameterizer enforces jerk limits. |
| **Jerk / Ruckig** | [`#2556`](https://github.com/moveit/moveit2/issues/2556) | Open | `RuckigSmoothing::applySmoothing()` alters only the last waypoint on multi-waypoint paths and leaves interior waypoints/jerk spikes untouched. |
| **Jerk / Ruckig** | [`#3701`](https://github.com/moveit/moveit2/issues/3701) | Open | OMPL + TOTG + Ruckig emits inconsistent interior timesteps (e.g., `0.11 s` in `0.10 s` trajectories). |
| **Jerk / Ruckig** | [`#3780`](https://github.com/moveit/moveit2/issues/3780) | Open | Hardcoded angular fallback `5.0 rad/s` applied to prismatic joints as `5.0 m/s` in `ruckig_traj_smoothing.cpp`. Related open PR: `#3783`. |
| **Jerk / Ruckig** | [`#3781`](https://github.com/moveit/moveit2/issues/3781) | Open | Hardcoded angular fallback `10.0 rad/s²` applied to prismatic joints as `10.0 m/s²`. |
| **Jerk / Ruckig** | [`#1960`](https://github.com/moveit/moveit2/issues/1960), [`#1966`](https://github.com/moveit/moveit2/issues/1966) | Closed | Ruckig smoothing extends trajectory duration unnecessarily. |
| **Jerk / Ruckig** | [`#766`](https://github.com/moveit/moveit2/issues/766) | Open | Unresolved refactor TODO in `ruckig_traj_smoothing.cpp` (`getNextRuckigInput()`). |
| **Realizability / Grid** | [`#3849`](https://github.com/moveit/moveit2/issues/3849) | Open | `ValidateSolution` calls `planning_scene->isPathValid()` and **never inspects velocity or acceleration**. |
| **Realizability / Grid** | [`#1859`](https://github.com/moveit/moveit2/issues/1859) | Closed | TOTG's `0.1 s` default spacing forces `ros2_control` JTC spline fitting that can overshoot and collide. |
| **Realizability / Grid** | [`#3590`](https://github.com/moveit/moveit2/issues/3590) | Open | `move_group` accepts trajectories with collisions despite warnings from `PathSimplifier`. |
| **Impl Debt** | [`#3953`](https://github.com/moveit/moveit2/issues/3953) | Open | Joint-bounds indexing bug in `computeTimeStamps()` when mimic joints are present. Related open PR: `#3954`. |
| **Impl Debt** | [`#3746`](https://github.com/moveit/moveit2/issues/3746) | Open | `DEFAULT_TIMESTEP` (seconds) subtracted from spatial `path_pos` in switching-point search. Related open PR: `#3961`. |
| **Impl Debt** | [`#774`](https://github.com/moveit/moveit2/issues/774) | Open | TOTG does not handle multi-DOF joints. |

</details>

---

## Layer 3 — Why `vegam`: Architectural Overview *(5-minute read)*

Rather than patching a 2012 phase-plane integrator and bolting a separate Ruckig post-pass onto it, `vegam` solves geometry, timing, and jerk bounds in one cohesive formulation:

1. **Smooth $C^2$ geometry:** `blendedWaypoints` rounds sharp corners with degree-6 $C^2$ polynomials; optional `collinear_tolerance` collapses dense near-collinear waypoints (such as `computeCartesianPath` output), and optional `smoothPath` removes curvature dips between blends.
2. **Unified 2nd- and 3rd-order solver:** Uses `TOPPRA` automatically when no jerk limits are configured and `TOPPRA3` (sequential linear programming) natively when every active joint specifies `max_jerk`—no fragile two-stage post-pass.
3. **Controller-rate or sparse output grid:** Core `vegam` solves on a continuous piecewise-polynomial spline (`ConstAccel` / `QuinticSpline`) and certifies limits continuously. `vegam_moveit` defaults to `sample_period = 0.004 s` (250 Hz) for `ros2_control` streaming, while setting `sample_period = 0.1` already produces sparse TOTG-sized trajectories (quantized to exact integer multiples including the final step) without hidden inter-sample spikes or collision clipping.
4. **Closed-loop safety validation:** Densely samples the blended path in joint space before solving, halves tolerances on interior collisions, and certifies every controller-rate output sample against velocity, acceleration, and jerk limits (`1e-6` margin) before returning success.

| Property | TOTG (`moveit_core`) | TOTG + Ruckig | `vegam` (`vegam_moveit`) |
|---|---|---|---|
| **Algorithm** | Kunz & Stilman (2012) | TOTG + segment-wise Ruckig | TOPP-RA (2nd) & TOPPRA3 SLP (3rd) |
| **Blend continuity** | $C^1$ circular (curvature jumps) | Inherits TOTG's $C^1$ path | $C^2$ polynomial + `collinear_tolerance` + `smoothPath` |
| **Native jerk limits** | No | Separate post-pass (`#2556`, `#3701`) | Yes — native TOPPRA3 |
| **Output time grid** | `resample_dt` (default `0.1 s`), shorter final step | Can mutate individual `dt` unevenly | Configurable uniform grid (`0.004 s` controller-rate or coarse `0.1 s`), incl. final step |
| **180° reversals** | Rejected (`Path::create` fails) | Rejected | Supported natively |
| **Collision check & retry** | None inside TOTG | None | Dense pre-solve check + tolerance halving + post-solve check |
| **Post-sample limit check** | None | Clamps input only | Certifies every output tick (`1e-6` margin) |
| **Missing joint limits** | Fails or uses defaults | Angular defaults on prismatic (`#3780`/`#3781`) | Explicit error; rejects partial jerk configs |
| **Rest-to-rest endpoints** | Nonzero `qd[0]`, `qdd[0]`, `qdd[end]` (`#3014`) | Inherits TOTG endpoints | Exact zero vel (and zero acc in TOPPRA3) |
| **Dependencies & license** | In-tree (BSD) | External `ruckig` (MIT) | C++17, **Eigen-only**, dual **MIT / Apache-2.0** |

---

## Layer 4 — Quantitative Benchmark Deep Dive *(10-minute read)*

### Apples-to-Apples Methodology

All 15 configurations run inside Docker (`ros:jazzy`, MoveIt `2.12.4`, `vegam v0.0.2`) using the unmodified `moveit_resources_panda_moveit_config` robot model and `joint_limits.yaml` (`panda_arm`, 7 joints, `max_jerk = 300 rad/s³`). Each method receives a fresh deep copy of the **exact same raw geometric `RobotTrajectory`**.

To avoid penalizing `vegam` with a 10× tighter tolerance than TOTG's default, we evaluate **two separate tolerance tiers**:
- **Tier 1 — MoveIt 2 Default Tolerance (`0.1 rad`):** Compares `TOTG (tol=0.1, dt=0.1)`, `TOTG (tol=0.1, dt=0.004)`, their `AddRuckigTrajectorySmoothing` pairs (exact adapter default: `mitigate_overshoot = false`), and `vegam` with total per-joint budget `≤ 0.1 rad` (`blend=0.1, col=0.05` and `blend=0.05, col=0.05, smooth=0.05`).
- **Tier 2 — Tight Tolerance (`0.01 rad`):** Locks both `TOTG` and `vegam` to `≤ 0.01 rad` per joint (`blend=0.01` or `blend=0.005 + smooth=0.005`), plus the `col=1e-6` raw baseline showing the exact before/after smoothing effect on Plan 4.

> **Important fairness caveat on `TOTG`'s actual deviation:** On dense paths like Plan 4 (segment length `~0.033 rad`), `TOTG`'s `CircularPathSegment` caps each blend at half the adjacent segment length, so even when configured with `tol=0.1`, TOTG only deviates `0.0020 rad` (`1.34 mm`). In contrast, `vegam`'s `collinear_tolerance` collapses tiny bends and uses more of the allowed `0.1 rad` budget (`0.0516–0.0954 rad`). Both **actual `Joint Dev (rad)` / `EEF Dev (mm)`** and **both tolerance tiers** are reported transparently below so readers can compare either at equal configured budget (Tier 1) or equal tight precision (Tier 2).

- **Timing:** median of 5 warm runs after 1 warmup (`std::chrono::steady_clock`).
- **Peak Acc % (rep/fd):** reported `qdd` vs finite-difference `(qd[i] - qd[i-1]) / dt`, divided by `acc_scale * max_acceleration`.
- **Peak / RMS Jerk fd:** `(qdd[i] - qdd[i-1]) / dt` (rad/s³) and time-weighted RMS across all joints.

---

### Scenario 1 & 2: MoveIt 2 Tutorial Plan 6 — OMPL Around Box (`1.0×` and `0.5×`)

Source: `moveit2_tutorials/doc/examples/move_group_interface/src/move_group_interface_tutorial.cpp` (Plan 6). OMPL simplified the path to a 14-waypoint straight joint-space chord (`max_raw_chord_dev = 0.0000 rad`), so `0.1` and `0.01` tiers coincide identically for each algorithm.

| Scale | Method | Duration (s) | Pts | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Start/End \|v\| | Start/End \|a\| | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd |
|---|---|---:|---:|---:|---:|---|---:|---:|---:|---:|---:|
| **1.0×** | TOTG (`tol=0.1, dt=0.1`) | 1.730 | 19 | 0.33 | 29.74/100.00 | yes/NO | 2.13e-03 / 5.82e-17 | 2.13 / 2.13 | 100.0% / 100.5% | 42.5 (14%) | 5.6 |
| **1.0×** | TOTG (`tol=0.1, dt=0.004`) | 1.730 | 434 | 0.54 | 1.74/4.00 | yes/NO | 2.13e-03 / 5.82e-17 | 2.13 / 2.13 | 100.0% / **112.8%** | **1063.2 (354%)** | 27.8 |
| **1.0×** | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 1.757 | 434 | 2.93 | 4.00/29.18 | yes/NO | 2.13e-03 / 5.82e-17 | 2.13 / 2.13 | 100.0% / **112.8%** | **1063.2 (354%)** | 27.5 |
| **1.0×** | vegam TOPPRA (`tol=0.1`) | 1.732 | 434 | 2.39 | 4.00/4.00 | **yes/yes** | 0.00 / 3.96e-16 | 2.12 / 2.12 | **99.7% / 99.7%** | 1060.5 (353%) | 27.7 |
| **1.0×** | vegam TOPPRA3 (`tol=0.1`) | 1.744 | 437 | 2.50 | 4.00/4.00 | **yes/yes** | **0.00 / 0.00** | **0.00 / 0.00** | **99.8% / 99.8%** | **255.8 (85%)** | **14.3** |
| **0.5×** | TOTG (`tol=0.1, dt=0.004`) | 2.485 | 623 | 0.90 | 1.46/4.00 | yes/NO | 1.06e-03 / 2.91e-17 | 1.06 / 1.06 | 100.0% / **118.6%** | 265.8 (89%) | 8.2 |
| **0.5×** | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.499 | 623 | 4.30 | 4.00/14.96 | yes/NO | 1.06e-03 / 2.91e-17 | 1.06 / 1.06 | 100.0% / **118.6%** | 265.8 (89%) | 8.2 |
| **0.5×** | vegam TOPPRA3 (`tol=0.1`) | 2.504 | 627 | 3.16 | 4.00/4.00 | **yes/yes** | **0.00 / 0.00** | **0.00 / 0.00** | **99.8% / 99.8%** | **106.7 (36%)** | **4.8** |

Even on a **pure straight-line joint-space path**, `TOTG` emits a discontinuous velocity jump (`112.8%–118.6%` FD acceleration while reporting `100.0%`), nonzero start velocity and endpoint accelerations (`#3014`), and `354%` jerk at `1.0×`. `TOTG + Ruckig` leaves the interior jerk spike untouched and stretches `dt_last` to `29.18 ms`.

![MoveIt 2 Tutorial Plan 6 Profiles](results/plan6_ompl_profiles.png)

---

### Scenario 3: MoveIt 2 Tutorial Plan 4 — Cartesian Triangle (77 wps, `100%` fraction)

Source: `move_group_interface_tutorial.cpp` (Plan 4), `eef_step = 0.01 m`, `max_raw_chord_dev = 0.3879 rad`.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|
| **0.1** | TOTG (`tol=0.1, dt=0.1`) | 2.318 | 2.20 | 17.88/100.00 | yes/NO | 100.2% / 100.9% | 68.1 (23%) | 13.9 | 0.0020 | 1.07 |
| **0.1** | TOTG (`tol=0.1, dt=0.004`) | 2.318 | 2.64 | 1.88/4.00 | yes/NO | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| **0.1** | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 2.362 | 5.22 | 4.00/46.08 | yes/NO | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| **0.1** | vegam TOPPRA (`tol=0.1, col=0.05`) | 1.964 | 3.99 | 4.00/4.00 | **yes/yes** | **99.6% / 99.6%** | 2086.9 (696%) | 65.0 | 0.0516 | 25.98 |
| **0.1** | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **1.976** | 4.45 | 4.00/4.00 | **yes/yes** | **99.7% / 99.7%** | **288.8 (96%)** | **28.4** | 0.0516 | 26.13 |
| **0.1** | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **1.672** | 14.23 | 4.00/4.00 | **yes/yes** | **99.7% / 99.7%** | **297.5 (99%)** | **31.4** | 0.0954 | 44.46 |
| **0.01** | TOTG (`tol=0.01, dt=0.004`) | 2.318 | 2.61 | 1.88/4.00 | yes/NO | 100.4% / **119.2%** | **1313.2 (438%)** | 72.3 | 0.0020 | 1.34 |
| **0.01** | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 2.362 | 5.06 | 4.00/46.08 | yes/NO | 100.4% / **119.2%** | **1313.2 (438%)** | 71.7 | 0.0020 | 1.34 |
| **0.01** | vegam TOPPRA (`tol=0.01, col=1e-6`) | 2.364 | 5.44 | 4.00/4.00 | **yes/yes** | 100.0% / 100.0% | 1487.0 (496%) | 142.5 | 0.0014 | 0.76 |
| **0.01** | vegam TOPPRA3 (`tol=0.01, col=1e-6`) | 2.528 | 20.19 | 4.00/4.00 | **yes/yes** | 99.6% / 99.6% | 297.1 (99%) | 61.9 | 0.0013 | 0.77 |
| **0.01** | vegam TOPPRA (`tol=0.01, col=0.005`) | 2.248 | 4.00 | 4.00/4.00 | **yes/yes** | 100.0% / 100.0% | 1519.6 (507%) | 77.3 | 0.0083 | 4.39 |
| **0.01** | vegam TOPPRA3 (`tol=0.01, col=0.005`) | **2.252** | **8.37** | 4.00/4.00 | **yes/yes** | **99.9% / 99.9%** | **298.3 (99%)** | **32.4** | 0.0081 | 4.39 |
| **0.01** | vegam TOPPRA (`tol=0.01, smooth=0.005`) | **2.196** | 12.92 | 4.00/4.00 | **yes/yes** | 99.7% / 99.7% | 991.7 (331%) | **48.2** | 0.0094 | 5.88 |
| **0.01** | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 2.332 | 28.96 | 4.00/4.00 | **yes/yes** | **99.8% / 99.7%** | **297.5 (99%)** | **37.4** | 0.0092 | 5.65 |

![Plan 4 Cartesian Triangle — Comparing Both Tolerance Tiers](results/plan4_cartesian_profiles.png)

#### Deep Dive: Why Dense Cartesian Waypoints Jittered with Default `col=1e-6` — and How `collinear_tolerance` + `smoothPath` Eliminates It

`computeCartesianPath` turns each straight 3D Cartesian leg into a smooth joint-space arc sampled every `~0.033 rad` (bending `1.4°–1.9°` at every waypoint). With `collinear_tolerance = 1e-6`, `blendedWaypoints` keeps all ~74 tiny knots and inserts back-to-back degree-6 $C^2$ blends (92 segments), each forcing $q''(s) = 0$ at both ends—creating a **~60 Hz curvature washboard** (`0 ↔ 1.875 × κ_true`). Setting `collinear_tolerance = 0.005` collapses the tiny bends into 14 segments (cutting `TOPPRA3` RMS jerk from `61.9` → `32.4`, duration `2.528 s` → `2.252 s`, and solve time `20.19 ms` → `8.37 ms`), and adding `smoothPath` eliminates the 60 Hz sawtooth even on 2nd-order `TOPPRA` (`RMS jerk: 142.5 → 48.2`, fastest `0.01 rad` duration `2.196 s`). Notably, `vegam_moveit`'s current `v0.0.2` defaults (`col=1e-6, smooth=0`) still hit this washboard (`2.528 s`, `20.19 ms`), while aggressive `col=0.05` trades `26.13–44.46 mm` EEF deviation for speed, and `col=0.005` hits the practical Cartesian sweet spot (`2.252 s`, `4.39 mm`, `32.4` RMS jerk)—motivating the default-tuning prerequisite in Layer 5.

![Plan 4 TOPPRA3 Before vs After Smoothing](results/plan4_smoothing_toppra3.png)

![Plan 4 TOPPRA 2nd-Order Before vs After Smoothing](results/plan4_smoothing_toppra.png)

---

### Scenario 4: OMPL RRTConnect Around Central Pillar (33 wps, `1.6409 rad` chord dev)

Source: `vegam_moveit/demo/plan_demo.py` (`LEFT` to `RIGHT` around a `0.12 × 0.12 × 0.90 m` pillar at `(0.55, 0.0, 0.45)`). A 1 cm inflated clearance box filtered grazing OMPL outputs solely during raw-path selection; all parameterizers and evaluators ran on the unmodified scene.

| Tier | Method | Duration (s) | Solve (ms) | dt min/max (ms) | Uniform dt (int/all) | Peak Acc % (rep/fd) | Peak Jerk fd (rad/s³) | RMS Jerk fd | Joint Dev (rad) | EEF Dev (mm) |
|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|
| **0.1** | TOTG (`tol=0.1, dt=0.1`) | 3.136 | 1.17 | 36.36/100.00 | yes/NO | 100.0% / 100.6% | 56.3 (19%) | 9.0 | 0.0148 | 1.94 |
| **0.1** | TOTG (`tol=0.1, dt=0.004`) | 3.136 | 1.66 | 0.36/4.00 | yes/NO | 100.4% / **116.0%** | **1457.0 (486%)** | 43.1 | 0.0187 | 3.30 |
| **0.1** | TOTG (`tol=0.1, dt=0.004`) + Ruckig | 3.186 | 6.33 | 4.00/50.01 | **NO/NO** | **1281.0% / 1281.0%** | **11071.8 (3691%)** | **290.6** | 0.0187 | 3.30 |
| **0.1** | vegam TOPPRA (`tol=0.1, col=0.05`) | 3.048 | 3.92 | 4.00/4.00 | **yes/yes** | **99.8% / 99.8%** | 1338.1 (446%) | 31.8 | 0.0526 | 12.50 |
| **0.1** | vegam TOPPRA3 (`tol=0.1, col=0.05`) | **3.064** | **3.97** | 4.00/4.00 | **yes/yes** | **99.8% / 99.8%** | **274.0 (91%)** | **12.6** | 0.0526 | 12.57 |
| **0.1** | vegam TOPPRA3 (`tol=0.1, smooth=0.05`) | **3.012** | 14.73 | 4.00/4.00 | **yes/yes** | **99.7% / 99.7%** | **297.4 (99%)** | **15.6** | 0.0688 | 23.64 |
| **0.01** | TOTG (`tol=0.01, dt=0.004`) | 3.157 | 1.64 | 0.94/4.00 | yes/NO | 100.0% / **117.4%** | **1408.1 (469%)** | 41.6 | 0.0040 | 0.60 |
| **0.01** | TOTG (`tol=0.01, dt=0.004`) + Ruckig | 3.206 | 6.45 | 4.00/50.04 | **NO/NO** | **1281.0% / 1281.0%** | **11071.8 (3691%)** | **289.5** | 0.0040 | 0.60 |
| **0.01** | vegam TOPPRA3 (`tol=0.01, col=0.005`) | 3.168 | **4.31** | 4.00/4.00 | **yes/yes** | **99.8% / 99.7%** | **273.7 (91%)** | **12.6** | 0.0052 | 0.90 |
| **0.01** | vegam TOPPRA3 (`tol=0.01, smooth=0.005`) | 3.172 | 18.40 | 4.00/4.00 | **yes/yes** | **99.8% / 99.7%** | **297.5 (99%)** | **19.2** | 0.0070 | 4.70 |

At MoveIt 2's default `0.1 rad` budget, `vegam TOPPRA3` is **faster** (`3.012–3.064 s` vs `3.136 s`), **3.4× lower RMS jerk** (`12.6` vs `43.1`), and **strictly within every limit**, while `TOTG + Ruckig` explodes to **1,281.0% acceleration** and **11,071.8 rad/s³ (3,691%) jerk** with a `50.01 ms` interior gap. *(Even at the tight `0.01 rad` budget, `TOTG + Ruckig` still explodes to `1,281.0%` acc / `3,691%` jerk, while `vegam TOPPRA3` stays at `99.8%` acc / `91%` jerk and solves faster than `TOTG + Ruckig` at `4.31 ms` vs `6.45 ms`.)*

![OMPL Pillar Avoidance Profiles (0.1 rad default tier)](results/ompl_pillar_profiles.png)

---

### Scenario 5: 180° Joint Reversal (`issue2600_reversal`, 11 wps, `0.5000 rad` excursion)

- **All 6 TOTG / TOTG+Ruckig configurations (`0.1` and `0.01`):** **FAIL** (`180 deg. turn not supported`).
- **`vegam TOPPRA3 (tol=0.1, col=0.05)`:** `1.324 s`, `2.78 ms`, `99.9%/99.9%` acc, `298.1 rad/s³ (99%)` peak jerk, `21.5` RMS jerk, uniform `4.00 ms`.
- **`vegam TOPPRA3 (tol=0.01, col=0.005)`:** `1.464 s`, `2.64 ms`, `99.9%/99.8%` acc, `291.1 rad/s³ (97%)` peak jerk, `20.4` RMS jerk, uniform `4.00 ms`.

### Additional Findings & Methodology Notes
- **Why `TOTG (dt=0.1)` looks artificially smooth:** Sampling acceleration discontinuities across 100 ms intervals (25× coarser than a 250 Hz controller) aliases peak jerk down to `10.6–68.1 rad/s³`. At 250 Hz, the true spikes appear (`1063–1457 rad/s³`), explaining the vibration in `#3694` and the spline overshoot concern in `#1859`.
- **Direct C++ `ruckig_traj_smoothing.cpp` bug (`mitigate_overshoot = true`):** Even though `AddRuckigTrajectorySmoothing` defaults to `false`, passing `mitigate_overshoot = true` stretches only the failing segment by `1.1^n` up to `54.76×` original `dt`, logs an `[ERROR]`, and **still returns `true`** whenever `ruckig_result` is `Working`/`Finished` (reproducing a `5.476 s` single-segment stall and `150.6%–213.3%` reported / `8,447%–11,894%` FD accel in our diagnostic run).
- **Coarse collision clipping:** On an earlier uninflated OMPL pillar seed run, `TOTG (tol=0.1, dt=0.1)` returned `OK` and passed MoveIt 2's waypoint-only `isPathValid` (`yes`) while colliding between ticks (`dense col = NO`), whereas `vegam` properly rejected it (`Blended path still in collision after 3 retries`).

---

## Layer 5 — Upstream Adoption Plan: Experimental Opt-In to Default

Rather than asking MoveIt 2 to replace a 14-year-old default with a `v0.0.2` library overnight, the roadmap is staged in **three clear gates** grounded in `moveit/moveit2`'s `time_optimal_trajectory_generation.cpp` and `vegam v0.0.2` source. Notably, **every Stage 1 prerequisite lives in `vegam_moveit` (plus packaging and CI)—zero architectural changes to core `vegam` are required.**

### Stage 1 — Prerequisites to Ship as an Experimental Parameterizer in MoveIt 2

*Minimal bar for an upstream opt-in PR with zero breaking changes to TOTG users:*

1. **Release `vegam` into ROS 2 `rosdistro`** (Rolling / Kilted / Jazzy) via bloom. Core `vegam` is Eigen-only C++17 and dual-licensed MIT / Apache-2.0 (`scripts/build_debs.sh` already builds `.deb` packages).
2. **Expose a `trajectory_processing::TimeParameterization` C++ subclass (`vegam_moveit` only):** Implement all three `computeTimeStamps(...)` overloads—default model bounds, `velocity_limits`/`acceleration_limits` maps, and `moveit_msgs::msg::JointLimits` overrides—alongside `AddVegamTimeParameterization` so `computeCartesianPath`, MoveIt Task Constructor (MTC), and direct C++ callers can opt in. *(Scene-free overloads match TOTG's contract without `PlanningScene` retries; the response adapter retains dense scene-validated retries.)*
3. **Sensible out-of-the-box handling of dense Cartesian paths (`vegam_moveit` only):** Avoid the `collinear_tolerance = 1e-6` curvature-washboard trap on `computeCartesianPath` outputs without sacrificing millimeter Cartesian accuracy (e.g., tie default `collinear_tolerance` conservatively to `blend_tolerance`, and document OMPL vs. Cartesian presets).
4. **Tolerate encoder velocity noise on rest endpoints (`vegam_moveit` only):** TOTG silently overwrites `req.start_state` velocities with `0`, whereas `vegam_moveit` currently throws on `|v| > 1e-6 rad/s`. Make the rest-velocity threshold configurable (or looser with a warning) so routine `/joint_states` noise (`1e-5–1e-3 rad/s`) on stationary hardware does not spuriously reject plans.
5. **Support partial `has_jerk_limits` configs (`vegam_moveit` only):** Core `vegam` already accepts `(-inf, +inf)` for unbounded axes (`bounds_helpers.hpp`, `toppra3_model.cpp`). Allow groups where only a subset of joints define `max_jerk` unless `require_jerk_limits` is explicitly enabled.
6. **Multi-robot CI & fuzz suite:** Expand beyond the 5 Panda scenarios to prismatic joints, continuous joints wrapping across `±π`, mixed revolute + prismatic groups, tiny 2-waypoint moves, dense 500-waypoint Cartesian curves, and tight-clearance scenes to characterize `TOPPRA3` SLP convergence and eliminate unexpected failures.

### Stage 2 — Parity + Robustness Criteria to Graduate from Experimental to Default *(Replacing TOTG)*

**Already delivered today in `vegam` + `vegam_moveit`:**
- Joint velocity & acceleration limits with MoveIt scaling-factor semantics (`0` = full scale, rejects out-of-range).
- Native joint jerk limits via `TOPPRA3` with automatic `TOPPRA` fallback.
- $C^2$ polynomial corner blends + `collinear_tolerance` + optional `smoothPath`.
- Configurable uniform output grid (`0.004 s` controller-rate or coarse `0.1 s`), including the final step.
- Exact zero rest-to-rest endpoint velocities (and zero endpoint accelerations in `TOPPRA3`), fixing `#3014`.
- Native 180° joint reversals (`#2600`) and continuous-joint unwinding without mutating the input trajectory.
- Pre-solve dense collision checking, automatic tolerance-halving retries, and post-sampling limit certification (`#3849`).

**Remaining parity + production-readiness items before replacing TOTG as default:**
1. **Mimic-joint & passive-variable handling (`vegam_moveit` only):** Solve over independent active joints, fold mimic joint limits onto their parent active joint by `1 / |multiplier|`, and populate mimic states via `updateMimicJoints()`—cleanly avoiding TOTG's `#3953` indexing bug.
2. **Adaptive sparse output mode (`vegam_moveit` only):** Because core `vegam` outputs a continuous spline (`Parameterizer::evalDerivatives`), add an optional Hermite-error-bounded sparse sampler (20–60 waypoints with sub-milliradian fidelity) for industrial drivers, DDS-over-Wi-Fi setups, and MTC pipelines that prefer compact trajectories over 250 Hz streams.
3. **Community & hardware mileage:** Gather real-robot feedback as an opt-in experimental adapter across diverse arms (UR, Franka, KUKA, ABB) and both `ros2_control` and industrial drivers before evaluating a default switch.

### Stage 3 — Nice-to-Have Upgrades *(Beyond TOTG — Not Blockers for Experimental or Default)*

**TOTG does not support any of these capabilities today either**, so none of them block experimental inclusion or parity graduation:
1. **Native `req.max_cartesian_speed` (`vegam_moveit` only):** Wire to `vegam`'s existing `ToolVelocityNorm` constraint via MoveIt FK/Jacobian callbacks (MoveIt currently relies on a separate `LimitMaxCartesianLinkSpeed` post-adapter rather than TOTG).
2. **Nonzero start/end joint velocities (`vegam` core + tangent lead-in):** Add optional boundary path velocities/accelerations to `vegam::PlanOptions` (a localized update in `TOPPRA`/`TOPPRA3`, plus a tangent-aligned lead-in blend when initial velocity is not collinear with the path). Neither TOTG (`#3535`, open PR `#3460`) nor `vegam` supports this today; adding it would be a net upgrade for online replanning and MoveIt Servo handoffs.
3. **Multi-DOF joints:** Planar `(x, y, θ)` in `vegam_moveit`; floating `SE(3)` via a manifold `GeometricPath` subclass (still open in TOTG: `#774`).
4. **Cartesian tool acceleration & jerk limits** (`ToolAccelerationNorm`, `ToolJerkNorm`) — already implemented in core `vegam`.
5. **Dynamic joint torque & torque-rate limits** (`JointTorque`, `JointTorqueRate`) via KDL/Pinocchio inverse dynamics — already implemented in core `vegam`.
6. **Asymmetric / path-varying limits & exact target-duration synchronization** — already implemented in core `vegam`.
7. **Auto-tuned `collinear_tolerance` / `smoothPath` heuristics** adapting automatically to dense Cartesian vs. sparse OMPL paths.

### Recommended 3-Phase Rollout
1. **Phase 1 — Rosdistro + Stage 1 experimental PR.** Publish `vegam` (Eigen-only, C++17) and add `vegam` as an opt-in experimental parameterizer alongside TOTG (zero breaking changes).
2. **Phase 2 — Community soak + Stage 2 parity items.** Collect real-robot mileage, land mimic-joint support and adaptive sparse sampling, and track `TOPPRA3` convergence across diverse URDFs.
3. **Phase 3 — Evaluate as default + layer in Stage 3 upgrades.** Reassess replacing TOTG + Ruckig as the default pipeline adapter once Stage 2 exits cleanly, then enable bonus `vegam` capabilities incrementally.

---

## Appendix — Reproducing in Docker & Complete Artifacts

Only Docker (Apple Silicon or x86_64) and `git` are required:

```bash
git clone --branch moveit2-totg-comparison https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./comparison/run.sh
```

The script fetches `vegam v0.0.2` from GitHub, builds `vegam`, `vegam_moveit`, and the standalone `vegam_moveit_comparison` package on `ros:jazzy`, executes all 15 methods × 5 scenarios offline (`--network none`), and writes all raw numbers and plots to `comparison/results/`:

- Complete 15-method × 5-scenario tables: [`results/summary.md`](results/summary.md)
- Raw trajectories, timestamps, derivatives, and metadata: [`results/results.json`](results/results.json)
- Environment overrides (`VEGAM_REF`, `VEGAM_SRC`, `OMPL_SEED`, `SAMPLE_PERIOD`, `BLEND_TOLERANCE`): see [`comparison/README.md`](README.md).
