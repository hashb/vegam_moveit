# MoveIt 2 TOTG vs `vegam` Comparison

Reproducible Docker benchmark and layered engineering proposal comparing MoveIt 2's default **TOTG**, **TOTG + Ruckig**, and [**`vegam`**](https://github.com/hashb/vegam) (`TOPPRA` and `TOPPRA3`) across **both** MoveIt 2's default tolerance (`0.1 rad`) and a tight precision budget (`0.01 rad`) on official MoveIt 2 Panda examples (ROS 2 Jazzy, MoveIt `2.12.4`, `vegam v0.0.2`).

Read the full 5-layer proposal—starting from a 1-minute executive summary down to the issue audit, benchmark deep dive, and the recalibrated **Experimental Prerequisites** → **Parity to Replace TOTG** → **Nice-to-Have Upgrades** roadmap—in **[`MOVEIT2_PROPOSAL.md`](MOVEIT2_PROPOSAL.md)**.

![MoveIt 2 Default Tolerance (0.1 rad) Comparison Summary](results/summary_comparison.png)

## Headline Results (MoveIt 2 Default `0.1 rad` Budget)

| Scenario | TOTG (`tol=0.1, dt=0.004`) | TOTG + Ruckig (default adapter) | `vegam TOPPRA3` (`tol=0.1, col=0.05`) | `vegam TOPPRA3` (`tol=0.1, smooth=0.05`) |
|---|---|---|---|---|
| **Plan 6: OMPL (1.0×)** | `1.730 s` · **112.8%** FD acc · **354%** jerk | `1.757 s` · **112.8%** FD acc · **354%** jerk | **`1.744 s` · 99.8% acc · 85% jerk** | **`1.744 s` · 99.8% acc · 85% jerk** |
| **Plan 6: OMPL (0.5×)** | `2.485 s` · **118.6%** FD acc · 89% jerk | `2.499 s` · **118.6%** FD acc · 89% jerk | **`2.504 s` · 99.8% acc · 36% jerk** | **`2.504 s` · 99.8% acc · 36% jerk** |
| **Plan 4: Cartesian Triangle** | `2.318 s` · **119.2%** FD acc · **438%** jerk | `2.362 s` · **119.2%** FD acc · **438%** jerk | **`1.976 s` · 99.7% acc · 96% jerk** | **`1.672 s` · 99.7% acc · 99% jerk** |
| **OMPL Pillar (33 wps)** | `3.136 s` · **116.0%** FD acc · **486%** jerk | `3.186 s` · **1281.0%** acc · **3691%** jerk | **`3.064 s` · 99.8% acc · 91% jerk** | **`3.012 s` · 99.7% acc · 99% jerk** |
| **180° Reversal (cf. `#2600`)** | **FAIL** (`180 deg. turn not supported`) | **FAIL** | **`1.324 s` · 99.9% acc · 99% jerk** | **`1.324 s` · 99.3% acc · 99% jerk** |

Full 15-method × 5-scenario tables (including the tight `0.01 rad` tier) and plots are in [`results/summary.md`](results/summary.md):
- [`results/summary_comparison.png`](results/summary_comparison.png) (`0.1 rad` apples-to-apples overview with `0.1 rad tol` line)
- [`results/plan4_cartesian_profiles.png`](results/plan4_cartesian_profiles.png) (Plan 4 comparing both `0.01` and `0.1 rad` tiers)
- [`results/plan4_smoothing_toppra3.png`](results/plan4_smoothing_toppra3.png) (Plan 4 `0.01 rad` before vs after — TOPPRA3)
- [`results/plan4_smoothing_toppra.png`](results/plan4_smoothing_toppra.png) (Plan 4 `0.01 rad` before vs after — 2nd-order TOPPRA)
- [`results/plan6_ompl_profiles.png`](results/plan6_ompl_profiles.png) (`0.1 rad` tier)
- [`results/ompl_pillar_profiles.png`](results/ompl_pillar_profiles.png) (`0.1 rad` tier)

## Reproduce with Docker

Only Docker (Apple Silicon or x86_64) and `git` are required:

```bash
./comparison/run.sh
```

The script fetches `vegam v0.0.2` from GitHub, builds `vegam`, `vegam_moveit`, and `vegam_moveit_comparison` inside `ros:jazzy`, executes all 15 methods × 5 scenarios offline (`--network none`), and regenerates everything under `comparison/results/`.

### Optional overrides

```bash
VEGAM_REF=main ./comparison/run.sh         # test a different vegam tag or branch
VEGAM_SRC=../vegam ./comparison/run.sh     # build against a local vegam checkout
OMPL_SEED=123 ./comparison/run.sh          # change the OMPL RNG seed
SAMPLE_PERIOD=0.002 ./comparison/run.sh    # change controller period (default 0.004 s)
BLEND_TOLERANCE=0.005 ./comparison/run.sh  # change Tier 2 tight tolerance (default 0.01 rad)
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
| `MOVEIT2_PROPOSAL.md` | Layered 5-part RFC-style proposal for experimental opt-in adoption, issue audit, and 3-stage roadmap |
