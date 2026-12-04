# HW02 solution

One-shot configuration-space, PRM, and A* implementation, using the supplied
single-destination helper. **Default mode only plans. Movement requires
`execute:=true`.** See [report.md](report.md) for theory, settings, measured results,
and limitations.

Receive the first valid static map, start and goal; plan once; optionally execute.
Later messages are ignored. Start a fresh world and node for another layout/run.
There is no dynamic-map updating or automatic replanning.

## Build

Use Ubuntu/WSL Bash, Ubuntu Python, and no active Conda/venv. From the repository
root, build HW02 without sourcing or rebuilding HW01:

```bash
source /opt/ros/jazzy/setup.bash
cd assignments/hw02/environment
colcon build --symlink-install --base-paths src --executor sequential
source install/setup.bash
cd ../../..
colcon --log-base assignments/hw02/my_solution/log build \
  --symlink-install --base-paths assignments/hw02/my_solution/src \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install --executor sequential
source assignments/hw02/my_solution/install/setup.bash
```

If dependencies are missing, follow the [provided installation guide](../environment/README.md).

## Run

In **every** terminal, from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
export ROS_DOMAIN_ID=42 GZ_PARTITION=hw02_phase1_20261120
```

Sourcing alone does not set the domain/partition. All terminals must match.
Start only one world; `gui:=true` includes physics, not just a viewer.

**A: fresh simulation** (use `gui:=false` for headless physics):

```bash
ros2 launch hw02_sim simulation.launch.py layout:=wide gui:=true
```

**B: observer, started before the implementation:**

```bash
ros2 run hw02_sim check_navigation --layout wide --timeout 300
```

**C: planner and optional execution:**

```bash
ros2 run hw02_solution planner_inputs --ros-args -p execute:=true -p seed:=0
```

For planning without movement, omit `execute:=true`. Repeat with matching
`mixed`/`blocked` launch and observer names. Stop the old planner and restart the
world for every new execution/seed; don't run manual movement or a second planner
concurrently. Ctrl+C cancels pending motion while ROS is still alive.

Expect `Plan:` and `Path found:`; an execution logs each waypoint and finally
`All waypoints reached`. **Only the observer's PASS verifies navigation.**
The blocked room publishes `no_path_found`, never requests movement, and stays
alive; leave the node running for at least three simulated seconds afterward.

Optional setup checks, before restarting for a planner demonstration:

```bash
ros2 run hw02_sim readiness_demo
python3 assignments/hw02/my_solution/read_map.py
python3 assignments/hw02/my_solution/move_demo.py
```

The two supplied examples are unchanged and are not assignment solutions.

## Settings and outputs

Startup-only/read-only parameters:

| Parameter | Default |
| --- | --- |
| `seed` | 0 |
| `samples` | 2000 accepted random vertices, plus start/goal |
| `neighbors` | 30 nearest candidates |
| `max_draws` | 20000, including rejections |
| `execute` | false |
| `figure_path` | `build/hw02/planner.png`; empty disables writing |

One bounded planning attempt per process; no automatic retries. No edge
length cutoff. Undirected neighbor choices can produce more than 30 neighbors.

All outputs are reliable/transient-local, in `map`:
`/hw02/cspace` (`OccupancyGrid`), `/hw02/roadmap` (`MarkerArray`),
`/hw02/planned_path` (`Path`), `/hw02/planner_status` (`String`).
Late subscribers receive the snapshot. Invalid initial inputs are logged rather
than used; later messages do not overwrite accepted inputs. Planning/export errors
publish `failed`; no partial route is executed. Figures are saved once, not
automatically deleted or maintained across runs.

Open the saved comparisons: [wide](figures/wide_seed0.png),
[mixed](figures/mixed_seed0.png), [blocked](figures/blocked_seed0.png).
Left: raw map. Right: inflated obstacles, blue PRM, green start, red goal, orange
selected path. No orange path is fabricated for the blocked room.

For an optional live map/path viewer:

```bash
rviz2 -d assignments/hw02/environment/src/hw02_sim/config/view.rviz
```

In Displays, untick **Raw map** and tick **Student configuration space** to see
inflation. RViz startup/subscriptions were verified, not manual GUI rendering;
a known [first-map shader warning](https://github.com/ros2/rviz/issues/463) is
documented upstream. PNGs do not depend on OpenGL.

## Tests

Use unused domains, never fake publishers in a live simulation's domain:

```bash
ROS_DOMAIN_ID=84 python3 -m pytest -q \
  assignments/hw02/tests/test_environment.py assignments/hw02/tests/test_motion.py
ROS_DOMAIN_ID=85 colcon --log-base assignments/hw02/my_solution/log test \
  --base-paths assignments/hw02/my_solution/src \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install \
  --packages-select hw02_solution --event-handlers console_direct+ \
  --return-code-on-test-failure
colcon --log-base assignments/hw02/my_solution/log test-result \
  --test-result-base assignments/hw02/my_solution/build --verbose
```

The suite covers geometry, seeded graphs, shortest paths, first-valid static
inputs, late ROS outputs, figures, and sequential/canceled movement.
The supplied helper handles contact, clock-stall and destination/response
timeouts, localization and measured arrival. Student code only waits for each
helper result, then advances on success or stops on failure. It does not duplicate
the helper's checks with its own pose subscriber/arrival watchdog.
Cancellation has a five-wall-second acknowledgement
budget; unconfirmed cancellation is an explicit error.

The [report](report.md) preserves the full seed matrix and verification record.
Current verification: 71 student cases and 21 supplied tests pass; all required
`wide`/`mixed` seeds 0/1/2 and blocked no-path pass the public observer. Actual
interrupt and helper-failure checks stop without a next waypoint.
Implementation is 623 lines instead of 770, without changing the seeded routes.
Builds, caches and logs remain ignored. PR #4 is intentionally a review draft;
names and formal course-submission metadata are deferred. HW01 is untouched.
