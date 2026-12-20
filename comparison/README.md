# MoveIt 2 TOTG vs `vegam` Comparison

Reproducible Docker benchmark and engineering proposal comparing MoveIt 2's default **TOTG** time parameterizer, **TOTG + Ruckig**, and [**`vegam`**](https://github.com/hashb/vegam) (`TOPPRA` and `TOPPRA3`) on official MoveIt 2 Panda examples (ROS 2 Jazzy, MoveIt `2.12.4`, `vegam v0.0.2`).

Read the full technical case and `moveit/moveit2` issue audit in **[`MOVEIT2_PROPOSAL.md`](MOVEIT2_PROPOSAL.md)**.

![MoveIt 2 Time Parameterizers Comparison Summary](results/summary_comparison.png)

## Headline Results

| Scenario | TOTG (matched, 250 Hz) | TOTG (matched) + Ruckig (default adapter) | `vegam` (TOPPRA3, jerk=300) |
|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.731 s` \| `114.5%` FD acc \| `1062 rad/s³` (354%) jerk | `1.758 s` \| `114.5%` FD acc \| `1062 rad/s³` (354%) jerk | **`1.744 s` \| `99.9%` acc \| `256 rad/s³` (85%) jerk** |
| **Plan 6: OMPL (0.5×)** | `2.486 s` \| `124.1%` FD acc \| `266 rad/s³` (89%) jerk | `2.500 s` \| `124.1%` FD acc \| `266 rad/s³` (89%) jerk | **`2.504 s` \| `99.9%` acc \| `107 rad/s³` (36%) jerk** |
| **Plan 4: Cartesian Triangle** | `2.318 s` \| `119.2%` FD acc \| `1313 rad/s³` (438%) jerk \| `1.34 mm` EEF dev | `2.362 s` \| `119.2%` FD acc \| `1313 rad/s³` (438%) jerk \| `1.34 mm` EEF dev | **`2.528 s` \| `99.6%` acc \| `297 rad/s³` (99%) jerk \| `0.77 mm` EEF dev** |
| **OMPL Pillar Avoidance (111 wps)** | `6.543 s` \| `117.5%` FD acc \| `1286 rad/s³` (429%) jerk | `6.592 s` \| **`6704.5%` FD acc** \| **`37756 rad/s³` (12585%) jerk** | **`6.512 s` \| `100.0%` acc \| `236 rad/s³` (79%) jerk** |
| **180° Joint Reversal (cf. `#2600`)** | **FAIL** (`180 deg. turn not supported`) | **FAIL** | **`1.464 s` \| `99.8%` FD acc \| `291 rad/s³` (97%) jerk** |

Full tables and plots are in [`results/summary.md`](results/summary.md):
- [`results/summary_comparison.png`](results/summary_comparison.png)
- [`results/plan6_ompl_profiles.png`](results/plan6_ompl_profiles.png)
- [`results/plan4_cartesian_profiles.png`](results/plan4_cartesian_profiles.png)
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
| `plot_results.py` | Generates `results/summary.md` and the 4 comparison PNGs from `results/results.json` |
| `benchmark_pkg/` | Standalone `ament_cmake` package (`compare_parameterizers` C++ executable) |
| `results/` | Generated `results.json`, `summary.md`, and PNG charts |
| `MOVEIT2_PROPOSAL.md` | Full RFC-style proposal, `moveit/moveit2` issue audit, analysis, and adoption roadmap |
