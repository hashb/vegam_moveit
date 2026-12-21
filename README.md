<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/brand/vegam-logo-dark.svg">
  <img src="docs/brand/vegam-logo.svg" alt="vegam" height="56">
</picture>

# vegam_moveit

Install guide and an RViz demo: **[moveit.vegam.fyi](https://moveit.vegam.fyi)**

MoveIt 2 (ROS 2) planning response adapter and C++ library for joint trajectory
time parameterization with [vegam](https://github.com/hashb/vegam) ([docs.vegam.fyi](https://docs.vegam.fyi/)).

`vegam_moveit/AddVegamTimeParameterization` drops into a MoveIt planning
pipeline after a geometric planner such as OMPL. It rounds polyline corners
with C2 blends, validates the blended path against the planning scene, and
computes a rest-to-rest trajectory sampled at your controller period.

If any active joint in the group has jerk limits configured in
`joint_limits.yaml` (or via `moveit_msgs/JointLimits` overrides), vegam runs
TOPPRA3—treating joints without jerk limits as unbounded (`±inf`) unless
`require_jerk_limits: true` is set. If no active joint has jerk limits, it
falls back to TOPPRA. Mimic joints are supported by folding their velocity,
acceleration, jerk, and position bounds onto their parent active joint and
propagating mimic positions, velocities, and accelerations in the output.

## Prerequisites

- **To use with MoveIt 2:** ROS 2 with MoveIt 2 (Jazzy or newer), `colcon`,
  and `rosdep`.
- **To just try the RViz demo:** only Docker (Apple Silicon or x86_64).

## Install from source

Because `vegam` is not in rosdistro yet, clone both repositories into one
colcon workspace:

```bash
# 1. Source ROS 2 and create a workspace
source /opt/ros/jazzy/setup.bash   # replace jazzy with your ROS 2 distro
mkdir -p ~/vegam_ws/src && cd ~/vegam_ws

# 2. Clone vegam (v0.0.4) and vegam_moveit
git clone --branch v0.0.4 https://github.com/hashb/vegam.git src/vegam
git clone https://github.com/hashb/vegam_moveit.git src/vegam_moveit

# 3. Install dependencies, build, and verify
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to vegam_moveit --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg prefix vegam_moveit
```

## Install as Debian packages

On Ubuntu 24.04, [`scripts/build_debs.sh`](scripts/build_debs.sh) builds
`ros-jazzy-vegam` and `ros-jazzy-vegam-moveit` with bloom. It fetches `vegam`
`v0.0.4` from GitHub automatically (override with `VEGAM_REF` or a local
`VEGAM_SRC`):

```bash
git clone https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./scripts/build_debs.sh
sudo apt install ./debs/ros-jazzy-vegam_*.deb ./debs/ros-jazzy-vegam-moveit_*.deb
source /opt/ros/jazzy/setup.bash
```

## MoveIt configuration

Merge [config/vegam.yaml](config/vegam.yaml) into your MoveIt config's pipeline
file (usually `config/ompl_planning.yaml`), replacing
`AddTimeOptimalParameterization` and any Ruckig smoothing entry in
`response_adapters` while keeping `ValidateSolution` after vegam:

```yaml
response_adapters:
  - vegam_moveit/AddVegamTimeParameterization
  - default_planning_response_adapters/ValidateSolution
  - default_planning_response_adapters/DisplayMotionPath
vegam:
  sample_period: 0.004
  blend_tolerance: 0.01
  collinear_tolerance: 0.005
  smooth_tolerance: 0.0
  rest_velocity_tolerance: 0.001
  max_blend_retries: 3
  require_jerk_limits: false
```

Parameters are read under `<pipeline_namespace>.vegam.*` (for example
`ompl.vegam.sample_period`):

| Parameter | Default | Description |
|---|---|---|
| `sample_period` | `0.004` | Output controller period in seconds (use a coarser period such as `0.1` for sparse output). |
| `blend_tolerance` | `0.01` | Per-joint corner rounding tolerance (rad or m, not Cartesian). |
| `collinear_tolerance` | `0.005` | Per-joint tolerance for collapsing nearly collinear intermediate waypoints before blending (clamped to `blend_tolerance`; `0` keeps all non-duplicate waypoints). Avoids curvature jitter on dense `computeCartesianPath` outputs. |
| `smooth_tolerance` | `0.0` | Optional per-joint deviation tube (rad or m) for `vegam::smoothPath()` after blending (`0` disables smoothing). |
| `rest_velocity_tolerance` | `0.001` | Max absolute endpoint velocity (rad/s or m/s) treated as rest, tolerating `/joint_states` encoder noise while rejecting moving starts or goals. |
| `max_blend_retries` | `3` | Extra attempts with halved tolerances on interior blend or simplification collisions (`0` disables retries). |
| `require_jerk_limits` | `false` | Reject groups unless every active joint has jerk limits configured. |
| `longest_valid_segment_fraction` | `0.01` | Max joint-space validation step as a fraction of the group's extent. If omitted under `vegam`, inherits `<ns>.<group>.longest_valid_segment_fraction` when set. |
| `max_solution_segment_length` | `0.0` | Optional absolute cap on the joint-space validation step (`0` = unset; required for unbounded prismatic joints). |
| `minimum_waypoint_count` | `2` | Minimum number of states sampled along a non-stationary path during pre-parameterization validation. |

Every active joint needs finite velocity and acceleration limits in the robot
model. To enable TOPPRA3, set `has_jerk_limits: true` and a positive
`max_jerk` in `config/joint_limits.yaml` (using your robot's own limits);
joints without jerk limits remain unbounded unless `require_jerk_limits: true`:

```yaml
joint_limits:
  panda_joint1:
    has_velocity_limits: true
    max_velocity: 2.175
    has_acceleration_limits: true
    max_acceleration: 3.75
    has_jerk_limits: true
    max_jerk: 300.0
```

Request scaling factors (`max_velocity_scaling_factor`,
`max_acceleration_scaling_factor`) follow MoveIt's convention where `0` means
full scale and values outside `[0, 1]` are rejected. `max_cartesian_speed` is
enforced natively via `vegam::constraint::ToolVelocityNorm` on
`cartesian_speed_limited_link` (or the group's last link if unset).

Rebuild and source your MoveIt config, restart `move_group` with the overlay
sourced, select OMPL, and click **Plan** in RViz. The `move_group` log should
show:

```text
Loaded adapter 'vegam_moveit/AddVegamTimeParameterization'
Calling PlanningResponseAdapter 'Vegam time parameterization'
```

## Try the RViz demo (Docker only)

```bash
git clone https://github.com/hashb/vegam_moveit.git
cd vegam_moveit
./demo/record.sh   # fetches vegam v0.0.4 and writes docs/media/demo.mp4
```

See [demo/README.md](demo/README.md) for options (`VEGAM_REF`, `VEGAM_SRC`,
`DEMO_MAX_JERK`, `DEMO_SEED`).

## Corner blending and collision checking

Because corner rounding moves the path slightly off the planner's polyline,
the geometric path is validated against the `PlanningScene` before running
vegam:

1. Continuous joints are unwound, exact duplicate waypoints are removed, and
   `vegam::PiecewisePolyPath::blendedWaypoints` rounds the polyline corners.
2. The blended path is densely sampled in joint space at the collision-checking
   resolution (`longest_valid_segment_fraction`, `max_solution_segment_length`,
   and `minimum_waypoint_count`), matching how MoveIt's
   `ModelBasedPlanningContext::interpolateSolution()` spaces motion checks,
   while also keeping every breakpoint, blend midpoint, and original waypoint
   position.
3. `PlanningScene::isPathValid` checks collisions, state feasibility, path
   constraints, and goal constraints on those samples.
4. If an interior sample on a blended path collides, `blend_tolerance` is
   halved and the path is rebuilt from the original waypoints without paying
   for a vegam solve on the colliding candidate. Endpoint failures, unblended
   or collinear paths, and non-collision failures fail immediately.
5. Once a collision-free path is found, vegam runs once and the controller-rate
   output is checked against joint limits and `PlanningScene::isPathValid`.

## Scope and limitations

- Rest-to-rest motions for groups of single-DOF revolute, continuous, or
  prismatic joints, including mimic joints whose root belongs to the group
  (no passive non-mimic or multi-DOF joints).
- Endpoint velocities exceeding `rest_velocity_tolerance` (default `1e-3`),
  moving joints outside the planning group, and `trajectory_constraints` are
  rejected.
- Existing timestamps and intermediate derivatives are overwritten; repeated
  waypoints do not add dwells, and a stationary path becomes a one-period hold.
- Paths requiring more than 100,000 validation or output intervals are
  rejected. On any failure the input trajectory is left untouched.

## C++ API

Link against `vegam_moveit::vegam_moveit` to call the parameterizer directly
outside a `PlanningPipeline`, either with scene validation (`parameterize()`)
or as a drop-in `trajectory_processing::TimeParameterization` subclass
(`VegamTimeParameterization`) for `computeCartesianPath` and MoveIt Task
Constructor:

```cmake
find_package(vegam_moveit REQUIRED)
target_link_libraries(my_node PRIVATE vegam_moveit::vegam_moveit)
```

```cpp
#include <vegam_moveit/time_parameterization.hpp>

vegam_moveit::Options options;
options.require_jerk_limits = true;

// Scene-validated API (throws on failure; input unchanged):
auto timed = vegam_moveit::parameterize(input, request, scene, options);

// Scene-free TimeParameterization API (matches TOTG's contract; returns bool):
vegam_moveit::VegamTimeParameterization totg_dropin(options);
bool ok = totg_dropin.computeTimeStamps(trajectory, vel_scale, acc_scale);
```

`parameterize()` returns a new `RobotTrajectory` and throws on invalid input,
solver failure, or failed scene validation. The response adapter catches
exceptions, logs the message, and sets `INVALID_MOTION_PLAN`.
`VegamTimeParameterization::computeTimeStamps()` supports all three MoveIt
overloads (model defaults, velocity/acceleration maps, and
`moveit_msgs/JointLimits` overrides including `has_jerk_limits`), logs errors,
and leaves `trajectory` unchanged on failure.

## Tests

```bash
cd ~/vegam_ws
source install/setup.bash
colcon test --packages-select vegam_moveit --return-code-on-test-failure
colcon test-result --verbose
```

## License

[MIT](LICENSE)
