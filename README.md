# mujoco-site-testbed

MuJoCo test bed for mobile manipulators on a construction site with moving workers: generated robot and site models, a
Livox Mid-360 lidar, a scenario catalog, run logs, and a ROS 2 Jazzy bridge with ros2_control.

![A scenario: the robot carrying its panel, an obstacle missing from the map ahead, tilted passages and a worker](docs/scenario.png)

The test bed simulates one robot on one site, for planners and controllers to be tested against. It has no planner of
its own: it takes base velocities and arm commands, and returns the robot's state, lidar scans and the ground truth.
Use it from C++ without ROS (fast, repeatable runs), or through ROS 2 as a robot would appear to Nav2 or MoveIt.

## What is in it

- **The robot.** A four-wheel skid-steer base (an 0.85 m long chassis), a six-axis arm carrying a 1.2 × 1.2 m panel,
  and a Livox Mid-360 on top of the chassis. The CAD is written in Python, and the URDF and the MuJoCo models are
  generated from it ([description/](description/README.md)).
- **The plant**, with one step API and two modes:
  - *Ideal*: the base and the arm follow the command exactly; contacts are detected but do not push.
  - *Realistic*: the base stands on its wheels on the ground (friction, a skid-steer controller's limiter, a
    0.5 s watchdog). The arm follows a joint trajectory through position servos with MuJoCo's inverse-dynamics
    feedforward. The command and state delays come from the robot profile. A planar base is also available, with a
    drive model (lag, slip, a skid map) that can be fitted to recordings.

  Physics runs at 2 ms with MuJoCo's `implicitfast` integrator.
- **The site.** A 50 × 40 m construction site of 604 boxes: a building with rooms, corridors and 1.05 m and
  1.30 m doors, a scaffold tunnel under a 1.42 m ledger, a yard store, a laydown chicane and a services corridor
  ([data/sites/](data/sites/construction_site_v2/boxes.yaml)). A generator turns any boxes file into a site
  model. The site's 2D occupancy map for a navigation stack
  ([map.yaml](data/sites/construction_site_v2/map.yaml), map_server's format) holds its boxes at a base's height.
- **The scenario catalog**: 12 scenarios, one per obstacle configuration
  ([data/scenarios/catalog.yaml](data/scenarios/catalog.yaml)). Each has a start, goals, and obstacles added
  to the site, and some have moving workers. They include:
  - doors narrower than the carried panel;
  - a narrow gap between braces raised above the base;
  - low beams the panel must pass under;
  - beams and boards tilted across a lane;
  - obstacles missing from the robot's map;
  - workers who cross or stop in the lane.
- **Moving workers.** Each worker walks between two points once the robot comes near, possibly several times with
  pauses between. It waits while the robot is close; it can also be told not to wait.
- **The lidar.** Livox's non-repetitive scan pattern at 10 Hz × 20000 points, with seeded noise. It comes from
  [mujoco-livox-mid360](https://github.com/Nassif101/mujoco-livox-mid360). Every point is labelled with what it hit
  (site, obstacle, worker, ground, robot, panel). Each point also carries the robot's configuration at the moment its
  ray was cast.
- **Ground truth for evaluation**:
  - the smallest distance between the robot and the world, with witness points;
  - contacts, counted in every physics substep;
  - self-clearance;
  - each worker's clearance to the robot and to the panel.
- **A scenario runner** for any controller: it runs the controller on a scenario, judges each goal from the ground
  truth, and writes the run's summary and log ([runner.hpp](include/site_testbed/runner.hpp)).
- **Run logs.** A compact binary format for a run's frames (state, scans, events), with its writer and reader
  ([run_log.hpp](include/site_testbed/run_log.hpp), [frames.hpp](include/site_testbed/frames.hpp)), for tools that
  record runs and play them back.
- **Live sessions** ([live.hpp](include/site_testbed/live.hpp)): a controller on a scenario behind a TCP stream, for a
  viewer that runs, pauses and steps it, such as [mujoco-unity-viewer](https://github.com/Nassif101/mujoco-unity-viewer).
- **Tools.**
  - `testbed_replay`: drives the robot open loop from recorded or scripted commands.
  - `testbed_export_model`: writes a scenario as one MJCF file for MuJoCo's `simulate`, and with `--known-map` the
    robot's map of it as a boxes file.
  - `tools/campaign.py`: runs a controller's tool over scenarios and seeds, tabulates the results, and finds where two
    runs part.
- **A ROS 2 Jazzy bridge** with the arm's ros2_control hardware, a launch file and an RViz configuration.

## Quick start (C++, no ROS)

Linux (x86-64 or aarch64), CMake 3.24 or newer, and a C++17 compiler:

```bash
sudo apt-get install cmake g++ libeigen3-dev libyaml-cpp-dev nlohmann-json3-dev zlib1g-dev libgtest-dev \
  python3-yaml python3-numpy python3-pytest        # the last three only for the Python tests
git clone https://github.com/Nassif101/mujoco-site-testbed && cd mujoco-site-testbed
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DSITE_TESTBED_ROS=OFF   # downloads MuJoCo 4.2.0 and the scan pattern
cmake --build build -j
ctest --test-dir build
```

`-DSITE_TESTBED_ROS=OFF` leaves the bridge out even when ROS 2 is sourced. On other systems, set `MUJOCO_ROOT` to a
MuJoCo 4.2.0 prefix holding `include/mujoco/` and `lib/` (only Linux is tested).

Drive the robot across the delivery yard (`v2_open_yard_nav`) at 0.5 m/s, open loop:

```bash
./build/testbed_replay examples/drive_open_yard.json out.json
```

`out.json` holds the base pose, its velocities and the arm joints every 0.1 s, the contacts and the workers' status.
The replay's input and output are described in [include/site_testbed/replay.hpp](include/site_testbed/replay.hpp).

Open a scenario in MuJoCo's viewer. The export carries a keyframe `start` with the robot at the scenario's start: in
`simulate`'s Simulation panel, choose Key 0 and press Load key.

```bash
./build/testbed_export_model showcase_nav showcase.xml
build/_deps/mujoco_release-src/bin/simulate showcase.xml
```

From your own C++ code:

```cpp
#include "site_testbed/plant.hpp"
#include "site_testbed/scenario.hpp"

namespace tb = site_testbed;

int main()
{
  const tb::RobotProfile profile = tb::load_profile(tb::data_dir() + "/robot/profile.yaml");
  const tb::Scenario scenario = tb::ScenarioCatalog().get("v2_worker_crossing_nav");
  tb::Plant plant(profile, tb::site_model_path(scenario), tb::PlantMode::Realistic);
  plant.reset(tb::to_setup(scenario), scenario.start, tb::start_joints(scenario, profile), /*seed=*/1);
  plant.enable_lidar();
  tb::PlantCommand command;
  command.v = 0.5;  // m/s forward; omega for the yaw rate; command.arm for the arm
  for (int k = 0; k < 300; ++k) {  // 6 s in steps of 20 ms
    command.stamp = plant.state().t;  // when it was sent: the plant applies its command delay
    const tb::PlantState & state = plant.step(command, 0.02);
    while (auto scan = plant.scan()) { /* scan->points, scan->cls: one Mid-360 scan */ }
    (void)state;
  }
  const tb::GroundTruth truth = plant.ground_truth();  // clearance, contacts
  return truth.contacts.empty() ? 0 : 1;
}
```

```cmake
find_package(mujoco_site_testbed REQUIRED)   # after `cmake --install build --prefix <prefix>`
target_link_libraries(my_app PRIVATE site_testbed::site_testbed)
```

### Running a controller

A controller reads a `SimRobot` and steps it; the runner starts the scenario, judges its goals in order from the ground
truth the controller never sees (reached: the true base pose within 0.15 m and 0.15 rad, the base at rest), and writes
`summary.json` and `run.mmlog` (Hello and State frames) when given a directory:

```cpp
#include "site_testbed/runner.hpp"

namespace tb = site_testbed;

class Forward : public tb::Controller
{
public:
  std::string name() const override { return "forward"; }
  void start(const tb::Scenario &, tb::SimRobot &) override {}
  bool cycle(tb::SimRobot & robot) override  // false: finished
  {
    tb::PlantCommand command;
    command.stamp = robot.time();
    command.v = 0.3;
    robot.step(command, 0.02);  // read robot.state() and robot.scan() before
    return robot.time() < 10.0;
  }
};

int main()
{
  tb::RunOptions options;
  options.scenario = "v2_open_yard_nav";  // seed 1, the realistic plant, the start perturbed by the seed
  options.out_dir = "run";
  Forward controller;
  const tb::RunResult result = tb::run_scenario(options, controller);
  // result.goals: reached, time_s, min_clearance_m, contact_steps; result.end: "finished", "time limit", "error: ..."
  return result.end == "finished" ? 0 : 1;
}
```

By default the run is in lockstep: the plant advances only when the controller steps it, so a run repeats exactly and
a slow controller costs nothing. With `options.realtime = true` (realistic mode) the plant runs on a thread of its own
at 1x: `step()` hands the command over and waits for the next 20 ms state (its `dt` is then 0.02); a controller that
is late gets the newest state, the plant drives on under its last command meanwhile, and `result.missed_cycles` counts
the cycles it missed (`SimRobot::cycles_advanced()` per step). `SimRobot::now()` is the plant's clock: in real time a
command's stamp and an arm trajectory's start time are `now()`, not the time of the state the controller read. The time
limit ends a run on the plant's clock, also one whose controller keeps stepping without returning: `step()` then throws
`TimeLimitReached`, which is not a `std::exception`, and a controller that catches everything must throw it on. The
runner calls the controller's `end()` after the last cycle, however the run ended: a controller with threads of its own
stops them there, while the robot still exists.

The installed package finds its data (robot, sites, scenarios, scan pattern) next to its library, even after it is
moved; `SITE_TESTBED_DATA` points it elsewhere. Errors are `std::exception`s that name what is wrong (catch
`std::exception`): `std::runtime_error` for files and data (a profile, a catalog), `std::invalid_argument` for inputs a
call cannot run with (a replay's input, a step's `dt`), `std::out_of_range` for a worker built in code outside the
plant's ranges, and `std::logic_error` for calls out of order (a lidar advanced before it is attached).

### Batches of runs

A closed loop amplifies the last bits of its arithmetic, so one run says little: judge a controller on many seeds.
`tools/campaign.py` (Python's standard library only) does the bookkeeping for any tool that takes a scenario, a seed
and an output directory and writes the runner's `summary.json` and `run.mmlog` there:

```bash
python3 tools/campaign.py run --command 'my_tool --scenario {scenario} --seed {seed} --out {out}' \
  --scenarios v2_open_yard_nav,v2_worker_crossing_nav --seeds 1-20 --out batch --jobs 4
python3 tools/campaign.py table batch            # or --format csv
python3 tools/campaign.py diverge batch/v2_open_yard_nav/seed_1 other_batch/v2_open_yard_nav/seed_1
```

`run` starts in a new or empty directory. It writes each run to `batch/<scenario>/seed_<n>/` and every run's exit
status and the end of its stderr to `batch/runs.json` (the tool's stdout is dropped); a run that fails does not stop
the batch. The command is split into arguments as a shell would split it, and no shell runs it. `table` gives one row
per scenario: the runs and how they ended, the runs that reached every goal with the Wilson 95 % interval, the median
and 90th percentile of the time to the last goal, the smallest clearance to the world, the smallest distance of the
robot or its panel to a worker, and the contact steps. `diverge` compares two runs of the same scenario and seed (two
builds of a controller, say): it names the first State frame at which their true base positions differ by more than
`--tolerance-m` (1 mm by default; two seeds already start up to about 3 mm apart) or whose times differ, and the first
goal whose result differs.

### Live sessions

`LiveSession` runs a controller for a client on the network, which chooses the scenario and starts, pauses and steps it:

```cpp
#include <atomic>

#include "site_testbed/live.hpp"

int main()
{
  Forward controller;  // as above; cycle()'s return value does not end a live run
  site_testbed::LiveSession session({}, controller);  // port 7700 of this machine only, the lidar on
  std::atomic<bool> stop{false};
  session.serve(stop);
}
```

[PROTOCOL.md](PROTOCOL.md) describes the stream. A client in Python that runs a scenario and prints where the robot is:

```python
import json, socket, struct

stream = socket.create_connection(("localhost", 7700)).makefile("rwb")

def send(**command):
    text = json.dumps(command).encode()
    body = struct.pack("<HI", 2, len(text)) + text + struct.pack("<I", 0)
    stream.write(struct.pack("<I", len(body)) + body)
    stream.flush()

send(cmd="hello", schema=3)
send(cmd="reset", scenario="v2_worker_crossing_nav")
send(cmd="run", speed=1.0)
while length := stream.read(4):
    body = stream.read(struct.unpack("<I", length)[0])
    kind, n = struct.unpack_from("<HI", body)
    header = json.loads(body[6:6 + n])
    if kind == 10:  # State: the first block starts with the true x, y, yaw
        print(header["t"], struct.unpack_from("<3f", body, 6 + n + 8))
```

A controller that also derives from `LiveController` takes part in the stream: it describes itself, adds its status to
every state and frames of its own (a route, a plan), and takes commands the session does not know (a goal).

## Quick start (ROS 2 Jazzy)

```bash
mkdir -p ws/src && cd ws/src && git clone https://github.com/Nassif101/mujoco-site-testbed && cd ..
rosdep install --from-paths src --ignore-src -y
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 launch mujoco_site_testbed testbed.launch.py scenario:=showcase_nav
sudo apt-get install ros-jazzy-teleop-twist-keyboard   # to drive the base from the keyboard, in another terminal:
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

![RViz: the robot, the lidar's points coloured by height, the site, and an obstacle missing from the map (red)](docs/rviz.png)

The launch file takes the following arguments:

| Argument | Default | Effect |
|---|---|---|
| `scenario` | `v2_open_yard_nav` | the catalog scenario to run |
| `catalog` | empty | another catalog file (empty: the test bed's); see [your own site](#your-own-site-and-scenarios) |
| `seed` | `1` | the lidar noise seed |
| `real_time_factor` | `1.0` | simulation speed against the wall clock |
| `arm_control` | `false` | when `true`, starts the arm's `joint_trajectory_controller` (action `/arm_controller/follow_joint_trajectory`) |
| `rviz` | `true` | starts RViz |
| `run_dir` | empty | when set, the ground truth of the run goes to `plant_truth.json` there |

`tools/smoke_bridge.sh` launches the bridge without RViz and checks the clock, a scan, the workers, the arm controller
with a goal, and that `/cmd_vel` moves the base. The launch file takes the URDF,
the meshes and the controller settings from the package's share directory; `SITE_TESTBED_DATA` changes only what the
bridge's plant reads.

| Topic | Type | Rate | Content |
|---|---|---|---|
| `/clock` | `rosgraph_msgs/Clock` | 100 Hz | simulation time; the bridge is the clock |
| `/odom`, `/tf` | `nav_msgs/Odometry`, `odom → base_footprint` | 50 Hz | the base's ground truth |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | the four wheels, then the six arm joints |
| `/livox/lidar` | `sensor_msgs/PointCloud2` | 10 Hz | `livox_frame`, one slot per ray (below) |
| `/scenario/movers` | `geometry_msgs/PoseArray` | 20 Hz | the workers' box centres in `map`, sorted by name |
| `/testbed/boxes` | `visualization_msgs/MarkerArray` | once, latched | the site (grey), obstacles on the map (orange) and off it (red) |
| `/cmd_vel` (subscribed) | `geometry_msgs/Twist` | | the base's command; the base brakes 0.5 s after the last one |

The lidar's cloud keeps the layout UnitySensors' Mid-360 publishes: the fields `x`, `y`, `z` and `intensity` (always 0)
lie in memory as y, z, x, intensity (read them by name, not by offset); a ray without a return is a point at the origin,
although `is_dense` is true; and the cloud holds the returns from the robot itself and from its panel. The panel is not
in the URDF, so RViz shows its points but not the panel. Crop the robot and its panel out (the panel overhangs the base:
1.24 m wide in carry) before a costmap or an octree takes the cloud.

## Scenarios

A scenario in [data/scenarios/catalog.yaml](data/scenarios/catalog.yaml):

```yaml
v2_unknown_pallet_nav:
  description: Across the open delivery yard with an unmapped pallet (1.2 x 0.8 x 1.0 m) standing on the straight route.
  start: [-5.0, -5.5, 0.0]          # map frame: x m, y m, yaw rad
  arm_pose: carry                    # a pose of data/robot/payload.json
  goals:
  - [4.0, -5.5, 0.0]
  timeout_s: 120
  obstacles:                         # boxes added to the site; z is the bottom's height (default 0)
  - {name: pallet, x: 0.0, y: -5.5, size_x: 1.2, size_y: 0.8, height: 1.0, known: false}
```

- `known: false` marks an obstacle the robot's map does not have; the robot can only learn of it from the lidar.
  `known_boxes()` gives the map that a planner would be given; `testbed_export_model SCENARIO OUT.xml --known-map
  OUT.yaml` writes it for one in another process.
- Obstacles may also have `yaw`, `roll` and `pitch`.
- Workers (`movers`) have a start, an end, a box size, a speed, the robot's trigger distance, a number of crossings
  and a pause between them.

| Scenario | Configuration |
|---|---|
| `v2_open_yard_nav` | Open ground: 10 m across the delivery yard |
| `v2_door_105_nav` | A door (B, 1.05 m) narrower than the carried panel |
| `v2_chicane_nav` | Clutter: the laydown yard's chicane of pallet stacks |
| `gap_turn_nav` | A 0.54 m gap between braces raised above the base, after a 90° turn |
| `tilt_beam_nav` | A beam sloping sideways across a 1.4 m lane |
| `tilt_gap_nav` | A leaning gap between a sloped beam and a board below it |
| `v2_unknown_pallet_nav` | An unmapped pallet on the route |
| `v2_low_beam_123_nav` | An unmapped beam 1.23 m high, below the panel's top |
| `v2_worker_crossing_nav` | A worker crossing the route |
| `v2_worker_stops_in_lane_nav` | A worker who steps onto the route and stays |
| `showcase_nav` | A tour: the pallet, the tilted passages, the low beam, a raised gap and a crossing worker |
| `tilt_fixture_nav` | Rolled, tilted and yawed boxes in one scene (a geometry fixture) |

The catalog's header documents every key. The loader rejects unknown or repeated keys and values the plant cannot run
with, and its error names the file, the scenario and the key.

### The site and the names

![The site from above, with the names the scenarios use](docs/site.png)

The plan names the site's places: the spine (the main road from the gate), the walkways W1 and W2 that cross it, the
building's doors A (1.30 m) and B (1.05 m), its corridor C1, hallway H, rooms R1 and R4, store S and east bay, the
scaffold tunnel with its H1 ledger at 1.42 m, the laydown yard, the delivery yard with its skip, the yard store and
the services corridor. The scenarios' descriptions use these names. In the scenario names, `_nav` marks a drive to a
goal.

### Your own site and scenarios

A catalog in a directory named `scenarios` finds its site beside it: for `<dir>/scenarios/catalog.yaml` with
`site: yard`, the site is `<dir>/sites/yard/`; otherwise, the test bed's `sites/yard/`. A relative catalog path counts
from the working directory.

```bash
mkdir -p my_site/sites/yard my_site/scenarios
# my_site/sites/yard/boxes.yaml: boxes: [{name, center: [x, y, z], size: [x, y, z], yaw, (roll, pitch)}, ...]
python3 tools/generate_site_model.py my_site/sites/yard/boxes.yaml my_site/sites/yard/site.xml
# my_site/scenarios/catalog.yaml: format: 1, site: yard, scenarios: {...} as in data/scenarios/catalog.yaml
./build/testbed_export_model my_scenario my_scenario.xml --catalog my_site/scenarios/catalog.yaml
ros2 launch mujoco_site_testbed testbed.launch.py catalog:=$PWD/my_site/scenarios/catalog.yaml scenario:=my_scenario
```

The replay takes `"catalog"` beside `"scenario"`. After editing a `boxes.yaml`, run the generator again: the site
model records the boxes file's checksum but the test bed does not compare it.

## The robot's data

![The robot in its neutral pose](docs/robot.png)

- [data/robot/profile.yaml](data/robot/profile.yaml) holds everything about the robot that the plant uses:
  - joints and limits;
  - the base's controller and drive;
  - the arm's servo gains (from a bandwidth rule) and passive terms;
  - contact settings;
  - delays;
  - the lidar.
- `payload.json` holds the panel and the arm's named poses.
- The URDF and the MuJoCo models are generated, and the tests check that the committed files equal what the generators
  write. [description/README.md](description/README.md) explains how to regenerate them.

## Tests

`ctest` runs the C++ tests, the generator and campaign tool tests, and the tools on the example. Under colcon, the
bridge's tests run too.

Five open-loop replays (driving, turning, an arm motion of every joint, and a drive into a column of the site) are
compared with a reference recorded by an earlier implementation of this plant on MuJoCo 3.17.0. On MuJoCo 4.2.0 they
agree to about 1e-10 (measured on aarch64; CI checks the test's 0.1 mm guard on x86-64 as well).

## Requirements and limits

- Linux on x86-64 or aarch64 for the automatic MuJoCo download; elsewhere, set `MUJOCO_ROOT`. The bridge needs
  ROS 2 Jazzy.
- The package installs MuJoCo 4.2.0's library and headers into its own prefix (colcon's default isolated install:
  `install/mujoco_site_testbed`). With `--merge-install` or a shared prefix such as `/usr/local`, they may shadow
  another MuJoCo; set `-DSITE_TESTBED_INSTALL_MUJOCO=OFF` and `MUJOCO_ROOT` to use that one instead.
- Simulation only.
- The robot's pose and the site's map are ground truth: no localization error, no mapping.
- One robot.

Future work:

- Synthetic localization errors, and a SLAM example in place of the ground-truth pose and map.
- More robots and sensors behind the same plant and runner.

## License and credits

- Apache-2.0, © 2026 Mohamad Nassif.
- [MuJoCo](https://github.com/google-deepmind/mujoco) (Apache-2.0) is downloaded at build time. When it is installed
  with this package, its license goes to `share/mujoco_site_testbed/mujoco/`.
- The Livox Mid-360 scan pattern (MIT, Livox, as [UnitySensors](https://github.com/Field-Robotics-Japan/UnitySensors)
  ships it) is downloaded at build time by mujoco-livox-mid360 and installed with its license. It is not part of this
  repository.
