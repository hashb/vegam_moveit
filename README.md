# vegam_moveit

Use [Vegam](https://github.com/hashb/vegam) to time a joint path in MoveIt 2.
This ROS 2 Jazzy response adapter runs after a planner such as OMPL. It rounds
corners, computes rest-to-rest motion and returns positions, velocities and
accelerations at the controller period.

- **All active joints have jerk limits** — Vegam uses TOPPRA3.
- **No active joint has a jerk limit** — Vegam uses TOPPRA. Set
  `require_jerk_limits: true` to reject this case.
- **Only some joints have jerk limits** — planning fails so configured limits
  cannot be silently dropped.

## Build

Use Ubuntu 24.04 with ROS 2 Jazzy, colcon and rosdep. You need the C++17
Vegam source package that exports `vegam::vegam` and provides
`<vegam/planner.hpp>`. Until that version is published in
[`hashb/vegam`](https://github.com/hashb/vegam), use a local checkout that
contains both `package.xml` and `include/vegam/planner.hpp`.

Run these commands in Bash, replacing the source path with your checkout.

```bash
source /opt/ros/jazzy/setup.bash
mkdir -p ~/vegam_ws/src
cd ~/vegam_ws
ln -s /absolute/path/to/vegam src/vegam
git clone https://github.com/hashb/vegam_moveit.git src/vegam_moveit

rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to vegam_moveit --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg prefix vegam_moveit
```

## Enable the adapter

Merge [config/vegam.yaml](config/vegam.yaml) into the OMPL pipeline settings
in your robot's MoveIt config package (typically `config/ompl_planning.yaml`).
Keep the planner and request adapters. Replace the time parameterization and
Ruckig smoothing entries in `response_adapters` with the Vegam entry. Keep
validation after Vegam.

```yaml
response_adapters:
  - vegam_moveit/AddVegamTimeParameterization
  - default_planning_response_adapters/ValidateSolution
  - default_planning_response_adapters/DisplayMotionPath
vegam:
  sample_period: 0.004
  blend_tolerance: 0.01
  max_blend_retries: 3
  require_jerk_limits: false
```

The adapter reads parameters at startup under the pipeline namespace, for
example `ompl.vegam.sample_period`. Set the period in seconds to match your
controller. The positive blend tolerance is per joint in radians or metres.
It does not specify a Cartesian tolerance.

If an interior sample collides, the adapter halves the blend tolerance,
rebuilds the path from the original waypoints, recomputes timing and checks
the new trajectory. It returns the first valid result. The default
`max_blend_retries: 3` allows four attempts with tolerances of 0.01, 0.005,
0.0025 and 0.00125. Set it to 0 to disable retries. Each retry adds planning
and scene validation time.

Invalid endpoints, paths with fewer than three distinct consecutive waypoints,
solver errors and validation failures without a collision do not trigger
retries. If all attempts collide, planning fails and the input stays unchanged.

Set velocity and acceleration limits for every active joint in the robot
model. To enable jerk limiting, also set `has_jerk_limits: true` and a positive
`max_jerk` for each joint in `config/joint_limits.yaml`. Use the robot's own
limits. Request scaling factors apply to velocity and acceleration respectively.
Zero means full scale, and values outside [0, 1] are rejected.

Rebuild and source your MoveIt configuration package if needed, then restart
`move_group` from a shell with the overlay sourced. Select OMPL and use **Plan**
in RViz. Look for `Vegam time parameterization` in the planning log.

## Supported motions and validation

Use untimed, rest-to-rest paths for groups of single-variable revolute or
prismatic joints. The adapter unwraps continuous joints, removes duplicate
positions and turns a stationary path into a one-period hold. Existing timing
and intermediate derivatives are replaced. A repeated waypoint does not
request a dwell.

Nonzero endpoint velocities (above 1e-6 in joint units per second), moving
joints outside the group, groups with mimic or multi-DOF joints, positive
`max_cartesian_speed` requests and `trajectory_constraints` are unsupported.
The adapter retains the input trajectory and reports a planning error if it
cannot produce a valid result.

Corner blending can change the collision-free path returned by the planner.
The adapter checks joint limits, collisions, feasibility and path constraints
at output times and between samples, with a validation interval no larger
than half the output period or 5 ms, whichever is smaller. It also checks
the final state against the requested goals. Motions exceeding 100,000
validation intervals are rejected.

These are sampled checks. They cannot prove continuous collision avoidance
or guarantee that a controller's own interpolation preserves the same limits.
Verify the trajectory and controller behavior in simulation before hardware use.

## Tests

```bash
cd ~/vegam_ws
source install/setup.bash
colcon test --packages-select vegam_moveit --return-code-on-test-failure
colcon test-result --verbose
```

The tests run without a physical robot or RViz. They load the plugin through
MoveIt, plan for a Panda arm with OMPL and run the standard `ValidateSolution`
adapter. Separate cases exercise both solvers, continuous joints, scaling,
collision rejection, intermediate feasibility and failure handling.

## C++ API

Applications with their own planning pipeline can link the exported library.

```cmake
find_package(vegam_moveit REQUIRED)
target_link_libraries(my_node PRIVATE vegam_moveit::vegam_moveit)
```

```cpp
#include <vegam_moveit/time_parameterization.hpp>

// input is a RobotTrajectory, request a MotionPlanRequest and scene a PlanningScene.
vegam_moveit::Options options;
options.require_jerk_limits = true;
auto timed = vegam_moveit::parameterize(input, request, scene, options);
```

The function returns a new trajectory and throws on failure. The plugin
converts exceptions to `INVALID_MOTION_PLAN` and logs the diagnostic.

## License

[MIT](LICENSE)
