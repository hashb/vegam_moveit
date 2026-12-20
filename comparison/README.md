# MoveIt 2 TOTG vs `vegam` Comparison

Reproducible Docker benchmark and engineering proposal comparing MoveIt 2's default **TOTG** time parameterizer, **TOTG + Ruckig**, and [**`vegam`**](https://github.com/hashb/vegam) (`TOPPRA` and `TOPPRA3`, with and without `collinear_tolerance` and `smoothPath`) on official MoveIt 2 Panda examples (ROS 2 Jazzy, MoveIt `2.12.4`, `vegam v0.0.2`).

Read the full technical case, `moveit/moveit2` issue audit, and dense-Cartesian smoothing analysis in **[`MOVEIT2_PROPOSAL.md`](MOVEIT2_PROPOSAL.md)**.

![MoveIt 2 Time Parameterizers Comparison Summary](results/summary_comparison.png)

## Headline Results

| Scenario | TOTG (matched, 250 Hz) | TOTG (matched) + Ruckig (default adapter) | `vegam` (TOPPRA3, `col=0.005`) | `vegam` (TOPPRA3, `col+smooth=0.005`) |
|---|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.732 s` \| `114.7%` FD acc \| `1063.4 rad/s³` (354%) jerk | `1.759 s` \| `114.7%` FD acc \| `1063.4 rad/s³` (354%) jerk | **`1.748 s` \| `99.6%` acc \| `255.0 rad/s³` (85%) jerk** | **`1.748 s` \| `99.6%` acc \| `255.0 rad/s³` (85%) jerk** |
| **Plan 6: OMPL (0.5×)** | `2.489 s` \| `116.0%` FD acc \| `265.9 rad/s³` (89%) jerk | `2.502 s` \| `116.0%` FD acc \| `265.9 rad/s³` (89%) jerk | **`2.508 s` \| `99.7%` acc \| `106.5 rad/s³` (35%) jerk** | **`2.508 s` \| `99.7%` acc \| `106.5 rad/s³` (35%) jerk** |
| **Plan 4: Cartesian Triangle** | `2.318 s` \| `119.2%` FD acc \| `1313.2 rad/s³` (438%) \| RMS `72.3` | `2.362 s` \| `119.2%` FD acc \| `1313.2 rad/s³` (438%) \| RMS `71.7` | **`2.252 s` \| `99.9%` acc \| `298.3 rad/s³` (99%) \| RMS `32.4`** | **`2.332 s` \| `99.7%` acc \| `297.5 rad/s³` (99%) \| RMS `37.4`** |
| **OMPL Pillar Avoidance (39 wps)** | `3.579 s` \| `125.0%` FD acc \| `1769.0 rad/s³` (590%) jerk | `3.618 s` \| `125.0%` FD acc \| `1769.0 rad/s³` (590%) jerk | **`3.512 s` \| `99.9%` acc \| `273.0 rad/s³` (91%) jerk** | **`3.484 s` \| `99.9%` acc \| `298.4 rad/s³` (99%) jerk** |
| **180° Joint Reversal (cf. `#2600`)** | **FAIL** (`180 deg. turn not supported`) | **FAIL** | **`1.464 s` \| `99.8%` FD acc \| `291.1 rad/s³` (97%) jerk** | **`1.464 s` \| `99.6%` FD acc \| `298.0 rad/s³` (99%) jerk** |

Full tables and plots are in [`results/summary.md`](results/summary.md):
- [`results/summary_comparison.png`](results/summary_comparison.png)
- [`results/plan4_smoothing_toppra3.png`](results/plan4_smoothing_toppra3.png) (before vs after on Plan 4 — TOPPRA3)
- [`results/plan4_smoothing_toppra.png`](results/plan4_smoothing_toppra.png) (before vs after on Plan 4 — 2nd-order TOPPRA)
- [`results/plan4_cartesian_profiles.png`](results/plan4_cartesian_profiles.png)
- [`results/plan6_ompl_profiles.png`](results/plan6_ompl_profiles.png)
- [`results/ompl_pillar_profiles.png`](results/ompl_pillar_profiles.png)

## Reproduce with Docker

Only Docker (Apple Silicon or x86_64) and `git` are required:

```bash
./comparison/run.sh
```

The script fetches `vegam v0.0.2` from GitHub, builds `vegam`, `vegam_moveit`, and `vegam_moveit_comparison` inside `ros:jazzy`, executes the benchmark offline (`--network none`), and regenerates everything under `comparison/results/`.

### Optional overrides

```bash
VEGAM_REF=main ./comparison/run.sh         # test a different vegam tag or branch
VEGAM_SRC=../vegam ./comparison/run.sh     # build against a local vegam checkout
OMPL_SEED=123 ./comparison/run.sh          # change the OMPL RNG seed
SAMPLE_PERIOD=0.002 ./comparison/run.sh    # change controller period (default 0.004 s)
BLEND_TOLERANCE=0.005 ./comparison/run.sh  # change blend/path tolerance (default 0.01 rad)
```

## Directory Layout

| Path | Description |
|---|---|
| `Dockerfile` | `ros:jazzy` image with MoveIt 2, Panda config, matplotlib, and built benchmark package |
| `run.sh` | Host wrapper that assembles the Docker context, builds, and writes outputs to `results/` |
| `run_in_container.py` | Loads unmodified `moveit_resources_panda` config via `MoveItConfigsBuilder`, runs benchmark, invokes plotting |
| `plot_results.py` | Generates `results/summary.md` and all 6 comparison PNGs from `results/results.json` |
| `benchmark_pkg/` | Standalone `ament_cmake` package (`compare_parameterizers` C++ executable) |
| `results/` | Generated `results.json`, `summary.md`, and PNG charts |
| `MOVEIT2_PROPOSAL.md` | Full RFC-style proposal, `moveit/moveit2` issue audit, smoothing analysis, and adoption roadmap |
