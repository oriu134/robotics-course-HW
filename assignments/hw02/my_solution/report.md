# HW02: Configuration Space, PRM and A*

**Students:** Osher Benzino and Or Fizitzki

The `hw02_solution` package does the following:

1. Reads the map, start and goal from ROS topics.
2. Builds the configuration space.
3. Builds its own PRM and searches it with its own A*.
4. Publishes the results.
5. If enabled, drives the route one waypoint at a time through the provided
   `RobotClient.go_to` helper.

It uses no reference planner, no hardcoded obstacle coordinates, and no logic
that depends on the layout name.

## 1. Build, run, dependencies and readiness

Tested on WSL2 Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15, Python 3.12,
NumPy 1.26, SciPy 1.11 and Matplotlib 3.6.

### Build (from the repository root)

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
```

### Source in every new terminal (from the repository root)

```bash
source /opt/ros/jazzy/setup.bash
source assignments/hw02/environment/install/setup.bash
source assignments/hw02/my_solution/install/setup.bash
```

### Run one demonstration

Start a fresh world for every run. Start the observer **before** the planner.

```bash
# Terminal A: simulation (gui:=true to watch Gazebo, rviz:=true for RViz)
ros2 launch hw02_sim simulation.launch.py layout:=wide gui:=false
```
```bash
# Terminal B: public observer
ros2 run hw02_sim check_navigation --layout wide --timeout 300
```
```bash
# Terminal C: plan and execute
ros2 run hw02_solution planner_inputs --ros-args -p execute:=true -p seed:=0
```

- Repeat this for `wide` and `mixed` with seeds 0, 1 and 2, and for `blocked`
  with seed 0. Stop all three terminals and restart the world between runs.
- Without `-p execute:=true` the node only plans and publishes; it never moves
  the robot.
- To save a figure, add `-p figure_path:=assignments/hw02/my_solution/figures/<name>.png`.
  The default is the git-ignored `build/hw02/planner.png`.

| ROS parameter | Default | Meaning |
| --- | --- | --- |
| `seed` | 0 | Random seed for PRM sampling |
| `samples` | 2000 | Free samples to accept |
| `neighbors` | 30 | Nearest candidates per node |
| `max_draws` | 20000 | Maximum random draws |
| `execute` | false | Drive the route through `go_to` |
| `figure_path` | `assignments/hw02/my_solution/figures/<name>.png` | Where to save the PNG; empty disables it |

### Declared dependencies

[package.xml](src/hw02_solution/package.xml) declares:

- ROS packages: `rclpy`, `nav_msgs`, `geometry_msgs`, `std_msgs`,
  `visualization_msgs`, `rcl_interfaces`, `builtin_interfaces`, `hw02_sim`,
  `hw02_interfaces`.
- Python: `python3-numpy`, `python3-scipy`, `python3-matplotlib`.
- Tests: `ament_flake8`, `ament_pep257`, `python3-pytest`.

### Readiness results

The simulation ran in terminal A (`layout:=wide gui:=false`), and these commands
ran in terminal B on 2026-12-02:

```bash
ros2 run hw02_sim readiness_demo
python3 assignments/hw02/my_solution/read_map.py
python3 assignments/hw02/my_solution/move_demo.py
```

```text
PASS: advancing clock
PASS: raw map
PASS: start/goal
PASS: fresh robot pose
PASS: live contact monitoring
PASS: map/base TF
PASS: go-to helper

Frame=map; size=320x240; resolution=0.025 m
Origin=(0.0, 0.0); occupied=8000; unknown=0
PASS: map received and saved to build/hw02/demo_map

PASS: fresh localization and helper
PASS: outward movement
PASS: return to start
```

All seven readiness checks and both examples passed. The world was restarted
after the movement example and before any demonstration.

## 2. Configuration space

The robot is a circle of radius 0.25 m. Adding the 0.05 m margin gives a planning
radius **R = 0.30 m**. A circle looks the same at every heading, so heading never
affects collisions and the configuration is just **q = (x, y)**. For a circle,
the configuration-space obstacle is the physical obstacle grown by R. After
growing every obstacle, the robot can be planned as a single point.

`inflate()` in [cspace.py](src/hw02_solution/hw02_solution/cspace.py) builds the
configuration space from the received `/map`:

- **Unknown cells:** every cell that isn't 0, including `-1` (unknown) and
  `100` (occupied), counts as an obstacle.
- **Cell area:** an occupied cell means the obstacle could be anywhere inside
  that square. Distance is therefore measured between the nearest edges of two
  cells, not their centers. With cell size s:
  $$d = s\sqrt{\max(|\Delta c|-1,0)^2 + \max(|\Delta r|-1,0)^2} \le R.$$
  A disc-shaped kernel built from this rule is applied with SciPy's
  `binary_dilation`. SciPy only does the array operation, not any planning.
- **Room boundaries:** every cell within 0.30 m of the map edge is blocked, even
  if the raw map had no wall cells there.
- **Rounding:** the 0.30 m limit is raised by one floating-point step, so a cell
  that is exactly 0.30 m away counts as blocked. The result may block slightly
  more than the true shape, but never less.

The result is published on `/hw02/cspace` with the original map metadata.

The map's row-major indexing (`data[row*width + column]`, column = X, row = Y)
and the received origin and resolution are used for every world-to-grid
conversion ([grid.py](src/hw02_solution/hw02_solution/grid.py)).

### Which gaps close

In configuration space each pillar grows from radius 0.40 m to
0.40 + 0.30 = **0.70 m**. Two pillars whose centers are Δ apart leave:

- a physical gap of Δ − 0.80 m;
- a configuration-space gap of Δ − 1.40 m.

The gap is open only if Δ > 1.40 m. The gap between the outer pillars and the
walls is 0.05 m, so it is always closed. Pillar centers are from
`hw02_sim/scenario.py`; the planner itself reads only `/map`.

| Layout | Column | Pillar centers (y) | Physical gaps (m) | C-space gaps (m) | Open gaps |
| --- | --- | --- | --- | --- | --- |
| `wide` | x = 3 and x = 5 | 0.45, 2.15, 3.85, 5.55 | 0.90, 0.90, 0.90 | 0.30, 0.30, 0.30 | all three, in both columns |
| `mixed` | x = 3 | 0.45, 1.70, 2.85, 4.40, 5.55 | 0.45, 0.35, 0.75, 0.35 | −0.15, −0.25, **0.15**, −0.25 | only y ≈ 2.85–4.40 (above the start) |
| `mixed` | x = 5 | 0.45, 1.60, 3.15, 4.30, 5.55 | 0.35, 0.75, 0.35, 0.45 | −0.25, **0.15**, −0.25, −0.15 | only y ≈ 1.60–3.15 (below the goal) |
| `blocked` | x = 4 | 0.45, 1.47, 2.49, 3.51, 4.53, 5.55 | 0.22 each | −0.38 each | none |

- **`wide`:** every gap between pillars stays open, with a 0.30 m corridor for
  the robot's center, so the straight line from start to goal is almost free.
- **`mixed`:** the 0.35 m and 0.45 m gaps are narrower than the robot's 0.50 m
  body, so they close. Only one gap per column stays open: the first is *above*
  y = 3 and the second is *below* it. That forces the route to go up, then down,
  then up again.
- **`blocked`:** every gap is 0.22 m, less than half the robot's width. The
  grown pillars and the walls form one continuous wall from bottom to top.

## 3. PRM

`build_prm()` in [roadmap.py](src/hw02_solution/hw02_solution/roadmap.py) builds
the roadmap:

1. **Start and goal** from `/hw02/start` and `/hw02/goal` are checked to be free
   and added as nodes 0 and 1.
2. **Sampling:** a seeded `random.Random(seed)` draws uniform points inside the
   map. A point is kept only if it is on a free configuration-space cell and isn't
   a duplicate. Sampling stops after 2000 accepted samples or 20000 draws. If
   the draw budget runs out first, planning fails explicitly instead of
   continuing with a partial graph.
3. **Candidate edges:** SciPy's `cKDTree` finds the 30 nearest nodes of each
   node. It's only used for this lookup. Duplicate pairs (A–B and B–A) are
   merged.
4. **Edge check:** `edge_is_free()` checks each candidate along its **entire
   length**. It doesn't sample points along the edge. For every blocked cell in
   the box around the segment, it calculates exactly whether the segment touches
   that square, using the parametric segment P(t), t ∈ [0, 1], intersected with
   the cell's x- and y-ranges. Touching an edge or corner counts as a collision.
   An endpoint outside the map raises an error. The map is a rectangle, and both
   endpoints must be inside it, so no accepted edge can leave the map.
5. **Graph:** accepted edges are stored in both directions, with cost equal to
   their Euclidean length.

| Setting | Value (same in every layout) |
| --- | --- |
| Accepted samples | 2000, plus start and goal |
| Nearest candidates | 30 per node |
| Maximum draws | 20000 |
| Seeds | 0, 1, 2 |
| Planning attempts | 1 per run; no retries |

**Why 2000/30:** a smaller 1000/15 roadmap missed the solvable `mixed` room,
whose open gaps are only 0.15 m wide in configuration space. Raising only one
of the two settings still missed one tested seed. 2000/30 solved every tested
seed with no layout-specific rules.

## 4. A*

`a_star()` in [search.py](src/hw02_solution/hw02_solution/search.py) is a
heap-based A* from node 0 (start) to node 1 (goal):

$$w(u,v)=\lVert u-v\rVert_2,\qquad h(v)=\lVert v-q_{goal}\rVert_2,\qquad f=g+h.$$

- The edge cost is the Euclidean edge length, stored when the PRM is built.
- The heuristic is the straight-line distance to the goal.
- A straight line is never longer than a path through the graph, so the heuristic
  never overestimates. A* therefore returns the **shortest route in the
  roadmap**. That isn't necessarily the shortest possible path in the room.
- Outdated heap entries are skipped. The route is rebuilt by following parent
  links from the goal back to the start.
- If the goal is unreachable in the graph, A* returns **no route**, never a
  partial one.

## 5. Execution and failure handling

`WaypointExecutor` in [execution.py](src/hw02_solution/hw02_solution/execution.py)
runs only if A* found a complete route and `execute:=true`:

- A timer runs every 0.1 s on the steady clock and checks the current
  `go_to` request. Nothing blocks, so ROS keeps processing callbacks the whole
  time.
- Only one `go_to(x, y)` request is ever pending. The next waypoint is sent only
  after the previous one reports success.
- Any failure stops the sequence, cancels movement and publishes `failed`. The
  failure can be a helper failure, a missing result, or the helper not appearing
  within 30 s. There is no automatic retry or resume.
- On Ctrl+C or SIGTERM, the node cancels pending movement and keeps ROS running
  for up to 5 s until the cancellation is confirmed.
- **No path:** `/hw02/planner_status` becomes `no_path_found` and no `go_to` is
  ever sent, so the robot stays stopped. The node keeps running until it is
  stopped, which is well over the required three simulated seconds.

Steering, arrival tolerance, contact detection and timeouts are done by the
provided helper. The node publishes no velocity commands of its own.

## 6. Outputs and figures

All outputs use the `map` frame and reliable/transient-local QoS:

| Topic | Type | Content |
| --- | --- | --- |
| `/hw02/cspace` | `nav_msgs/OccupancyGrid` | Inflated map, same metadata as `/map` |
| `/hw02/roadmap` | `visualization_msgs/MarkerArray` | Samples, accepted edges, start and goal |
| `/hw02/planned_path` | `nav_msgs/Path` | Start-to-goal route; empty if there is no path |
| `/hw02/planner_status` | `std_msgs/String` | `planning`, `path_found`, `executing`, `completed`, `no_path_found`, `failed` |

Each figure shows the physical map on the left. On the right it shows the
configuration space (black), the PRM samples and edges (blue), the start
(green), the goal (red) and the selected path (orange). Both panels use world
coordinates with `origin='lower'`, so they match Gazebo.

![Wide room, seed 0](figures/wide_seed0.png)

**`wide`:** all gaps between pillars stay open after inflation. The route is
nearly straight, at 6.02 m against a 6.00 m straight-line distance.

![Mixed room, seed 0](figures/mixed_seed0.png)

**`mixed`:** most gaps close. The route goes up through the only open gap at
x = 3, then down through the only open gap at x = 5.

![Blocked room, seed 0](figures/blocked_seed0.png)

**`blocked`:** the grown pillars form a solid wall. The roadmap fills both halves
but has no edge across, and no route is drawn.

## 7. Planning and execution results

All runs used 2000 samples, 30 neighbors, a 20000-draw limit, one attempt and
zero retries. Each run used a fresh world, with the public observer started
before the planner. Planning time is the `perf_counter` time for C-space,
PRM and A*. It doesn't include ROS startup, figure drawing or driving, and
depends on the machine.

| Layout | Seed | Nodes | Edges | Draws | Retries | Planning (s) | Path length (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 2002 | 33374 | 3398 | 0 | 0.4975 | 6.019696 |
| `wide` | 1 | 2002 | 33470 | 3516 | 0 | 0.4708 | 6.018796 |
| `wide` | 2 | 2002 | 33554 | 3375 | 0 | 0.4731 | 6.022393 |
| `mixed` | 0 | 2002 | 33525 | 3674 | 0 | 0.4745 | 6.692012 |
| `mixed` | 1 | 2002 | 33591 | 3777 | 0 | 0.4614 | 6.681439 |
| `mixed` | 2 | 2002 | 33496 | 3696 | 0 | 0.4813 | 6.690267 |
| `blocked` | 0 | 2002 | 33407 | 3054 | 0 | 0.4455 | no path |

| Layout | Seed | `go_to` calls | Final error (m) | Wall time (s) | Public observer |
| --- | --- | --- | --- | --- | --- |
| `wide` | 0 | 19 | 0.015511 | 87.218 | PASS, stopped, no contact |
| `wide` | 1 | 20 | 0.016903 | 87.851 | PASS, stopped, no contact |
| `wide` | 2 | 19 | 0.016527 | 87.113 | PASS, stopped, no contact |
| `mixed` | 0 | 21 | 0.017602 | 101.520 | PASS, stopped, no contact |
| `mixed` | 1 | 20 | 0.017866 | 96.102 | PASS, stopped, no contact |
| `mixed` | 2 | 21 | 0.019169 | 99.847 | PASS, stopped, no contact |
| `blocked` | 0 | 0 | n/a | 12.995 | PASS, no path, no movement |

The observer independently checked four things in every solvable run:

- arrival within 0.10 m;
- the robot stopped for two simulated seconds;
- fresh physics data;
- no wall or pillar contact.

The largest final error was 0.019 m. The action's own success result was not
used as evidence.

## 8. No path in `blocked`, and sampling limits

**Bounded result:** in `blocked`, sampling accepted all 2000 samples after 3054
of the 20000 allowed draws. The PRM was built with 33407 edges, but none of them
crosses the wall of grown pillars, so start (node 0) and goal (node 1) are in
separate parts of the graph. A* emptied its queue and returned no route. The
node published `no_path_found` and an empty path, and sent zero `go_to`
requests. The observer confirmed that the robot never moved.

**What a missing path does and doesn't prove:** a PRM is random, with a finite
number of samples. If it finds no route, that only shows *this roadmap* has
none. A narrow passage may simply have received no samples. That's what happened
with the 1000/15 settings in `mixed`: the room is solvable, but the smaller
roadmap missed its 0.15 m openings. More samples, more neighbors or a different
seed can find such passages.

`blocked` is different. Section 2 shows that every gap is closed in the
configuration space itself (0.22 m physical gaps, −0.38 m after inflation). The
open space is split into two separate regions, so no number of samples could
connect start and goal. The PRM result agrees with the geometry. The planner
doesn't use the layout name to decide this.

## 9. Tests

From the repository root, after building and sourcing, using ROS domains with no
simulation running:

```bash
ROS_DOMAIN_ID=84 python3 -m pytest -q \
  assignments/hw02/tests/test_environment.py assignments/hw02/tests/test_motion.py
ROS_DOMAIN_ID=85 colcon --log-base assignments/hw02/my_solution/log test \
  --base-paths assignments/hw02/my_solution/src \
  --build-base assignments/hw02/my_solution/build \
  --install-base assignments/hw02/my_solution/install \
  --packages-select hw02_solution --return-code-on-test-failure
colcon --log-base assignments/hw02/my_solution/log test-result \
  --test-result-base assignments/hw02/my_solution/build --verbose
```

On 2026-12-02 all 21 provided tests and all 71 package tests passed. The package
tests cover:

- grid conversion and C-space inflation, including unknown cells, boundaries and
  cell area;
- full-length edge checks, including corners and grid lines;
- deterministic PRM construction for a fixed seed;
- A* shortest paths and disconnected graphs;
- input handling and published outputs;
- figures;
- waypoint sequencing, failure and cancellation.

The tests use fake ROS publishers, so they don't replace the simulation results
in section 7.

## 10. Limitations

- Only static, axis-aligned maps and a circular robot are handled. A
  non-circular robot would need (x, y, θ).
- Conservative rasterization can close a gap that is only barely passable in
  continuous space. The radius is never reduced to prevent that.
- The planner runs once per process. A new run needs a restarted world and
  node.
- RViz startup was checked, but not its on-screen rendering. The PNG figures
  were inspected directly.
