# The live stream

A live session ([live.hpp](include/site_testbed/live.hpp)) runs a controller on a scenario and streams it to one TCP
client, which chooses the scenario and runs, pauses and steps it. A run log (`*.mmlog`,
[run_log.hpp](include/site_testbed/run_log.hpp)) holds the same frames. A client needs TCP, JSON, little-endian
integers and 32-bit floats; [frames.hpp](include/site_testbed/frames.hpp) is the C++ codec.

## Frames

```
[u32 length][u16 type][u32 json_length][json][u32 n_blocks]{[u32 n_floats][float32 × n_floats]}
```

Integers and floats are little-endian. `length` counts the bytes after itself. The JSON (UTF-8) is the frame's header;
the blocks are flat arrays whose layout the type sets. A client skips a type it does not know.

| Type | Value | |
|---|---|---|
| Hello | 1 | server: once at connect, and the header of every run |
| Control | 2 | client: a command |
| Event | 3 | server: an answer, or something that happened |
| State | 10 | server: the robot and the world after every cycle of the controller, usually 0.02 s of simulation |
| Scan | 12 | server: a lidar scan (10 per second of simulation) |
| Plans, Prediction, Goal, Route | 11, 13, 20, 21 | the controller's, with a content of its own |

Units are m, rad, s; poses are in the map frame. Angles `rpy` are roll, pitch and yaw about the map's fixed axes:
R = Rz(yaw) Ry(pitch) Rx(roll).

## A session

1. The client connects and gets a Hello `{schema, server, mode, catalog, scenarios}`; `mode` is `realistic` or `ideal`.
   A run's Hello has `scenario` instead of `scenarios`.
2. It sends `{"cmd": "hello", "schema": 3}` within 5 s. With another schema it gets an `error` event and is
   disconnected.
3. `reset` starts a run, paused: the client gets the run's Hello and a State.
4. `run` and `step` advance it. After each cycle come its State, the scans that ended in it, and the controller's
   frames, in this order.

The server has one client at a time; another one waits until the first has left. A client that leaves pauses the run.
The next one finds it as it was: after its hello, if there is a run, it gets the run's Hello, a State, and what the
controller adds (its goal and route, say), or `run_stopped` again if the controller had failed. Closing the sending side
counts as leaving.

The server buffers 4 MiB for a slow client. Beyond that it drops State, Scan, Plans and Prediction frames and says so
(`dropped`); the others are always sent. A client that falls 64 MiB behind is disconnected, as is one that sends a
malformed frame or one over 64 KiB, or takes nothing for half a minute.

The simulation and the controller take turns whatever the speed, so the same commands at the same cycles give the same
run.

## Commands

| `cmd` | Fields | |
|---|---|---|
| `hello` | `schema` | Required first. |
| `list_scenarios` | | Answered by the event `scenarios {scenarios}`. |
| `reset` | `scenario`, `seed` (1) | A new run, paused. The seed moves the start by up to 1 mm and 1 mrad and drives the noise. A scenario that cannot be set up is an `error`, and the run before stays. When the controller cannot start on it, there is no run any more (`run_stopped`). |
| `run` | `speed` (1) | Runs at `speed` times real time; 0: as fast as it goes. Takes the place of steps still to be run. |
| `pause` | | |
| `step` | `n` (1), up to 500 | Runs `n` cycles as fast as they go, then pauses. Steps sent while others run are added to them; a run at a speed ends with them. |
| `move_body` | `name`, `center` [x, y, z], `yaw` (0) | Puts one of the run's `reserved` bodies there: an obstacle that appears mid-run. The lidar sees it; the robot's map does not have it. Answered by a State. |

`run`, `pause` and `step` have no answer but the States. Any other command goes to the controller, which answers with an
event of its own. A command that cannot be done is answered by `error {reason}` and changes nothing. `run`, `step`, `move_body` and the controller's commands need a `reset`
first.

## Events

The header's `event` names it; those of a run have its time `t`.

| `event` | Fields | |
|---|---|---|
| `error` | `reason` | The answer to a command that could not be done. |
| `scenarios` | `scenarios` | |
| `contact` | `robot_geom`, `other_geom`, `depth` | The robot touched something, after at least 1 s without a contact. |
| `behind` | `requested_speed`, `achieved_speed` | The run has fallen half a second behind the speed asked for and goes on from there. At most once a second. |
| `dropped` | `frames` | How many frames the client missed since the last time. At most once a second. |
| `run_stopped` | `reason` | The controller failed. The run is over; `reset` starts another. |
| `warning` | `reason` | Something went wrong that does not hold the run, its log for one. |

## Headers and blocks

**Hello of a run**

- `schema`, `scenario`, `seed`, `mode`, `catalog`, `lidar`, `perturb_start`;
- `site`, `site_checksum`: the site's name and the checksum of its boxes file;
- `site_boxes`: every box of the site, `{name, center [3], size [3], rpy [3]}`;
- `boxes`: what the scenario adds, the same with `known` (false: the robot's map lacks it);
- `movers`: the workers, `{name, size [3]}`; `reserved`: the bodies `move_body` can place, `{name, size [3]}`;
- `start` [x, y, yaw]; `goals`, the scenario's, [[x, y, yaw], …];
- `controller`: `name`, and what it says of itself;
- `layout`: the State's blocks in words.

A run log of the scenario runner ([runner.hpp](include/site_testbed/runner.hpp)) has no `site_boxes` and no `reserved`,
its `controller` is the name alone, and it adds the runner's options.

**State**

- `t`; `contacts`: how many contacts the robot has now; `min_clearance_m`: its distance to the nearest thing, null
  beyond 2 m;
- `movers`: [[name, x, y], …]; `bodies`: the placed ones, [[name, x, y, z, yaw], …], absent while there are none;
- `controller`: what it says of the cycle, absent for one that says nothing (a live session); `goal`: the number of the
  goal, from 0 (a run log).

| Block | Floats | |
|---|---|---|
| 0 | 9 | the true base pose x, y, yaw and the six arm joints |
| 1 | 9 | the same as the robot measures it (the profile's state delays) |
| 2 | 8 | measured: forward speed, yaw rate, the six joint velocities |

**Scan**

- `t`, `t_start`: the scan's end and start; `scan`: its number; `rays`: how many were cast (one without a hit leaves no
  point); `layout`: the blocks in words.

| Block | Floats | |
|---|---|---|
| 0 | 3 n | the points x, y, z in the map frame |
| 1 | n | what each hit: 0 site, 1 scenario obstacle, 2 worker or placed body, 3 ground, 4 robot, 5 panel, 6 other |
| 2 | n | the time of each from `t_start` |
