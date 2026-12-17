#!/bin/bash
# A smoke test of the ROS 2 bridge: launches the test bed without RViz and with the arm's controllers, then checks that
# the clock runs, a lidar scan arrives, the workers are published, the arm controller is active and follows a goal,
# and /cmd_vel moves the base. Exits 0 when every check passes. Needs a sourced workspace with mujoco_site_testbed.
#   tools/smoke_bridge.sh [SCENARIO]
set -u
set -m  # job control: the launch runs in its own process group with SIGINT handled normally (a script's background
        # job otherwise ignores SIGINT, and so would the nodes it starts)
SCENARIO=${1:-v2_open_yard_nav}
LOGDIR=$(mktemp -d)
LOG=$LOGDIR/launch.log
# the ROS CLI daemon, which the checks may start: stopped at the end if it was not running before
ros2 daemon status 2>/dev/null | grep -q 'is running' && DAEMON_BEFORE=1 || DAEMON_BEFORE=0
ros2 launch mujoco_site_testbed testbed.launch.py scenario:="$SCENARIO" rviz:=false arm_control:=true > "$LOG" 2>&1 &
LAUNCH=$!
# stop the launch as Ctrl-C would (it stops its nodes), at most 30 s, then its whole process group
stop_launch() {
  [ -n "${PUBLISHER:-}" ] && kill $PUBLISHER 2>/dev/null
  kill -INT $LAUNCH 2>/dev/null
  for _ in $(seq 30); do
    kill -0 $LAUNCH 2>/dev/null || break
    sleep 1
  done
  kill -0 $LAUNCH 2>/dev/null && kill -KILL -- -$LAUNCH 2>/dev/null
  (( DAEMON_BEFORE )) || ros2 daemon stop > /dev/null 2>&1
  rm -rf "$LOGDIR"
}
fail() {
  echo "smoke_bridge: FAILED: $1" >&2
  tail -n 30 "$LOG" >&2
  stop_launch
  exit 1
}
trap stop_launch EXIT

# a lidar scan with points (the bridge is up and stepping)
WIDTH=$(timeout 60 ros2 topic echo --no-lost-messages --once --field width /livox/lidar sensor_msgs/msg/PointCloud2 2>/dev/null | head -n 1)
[[ "$WIDTH" =~ ^[0-9]+$ ]] && (( WIDTH > 1000 )) || fail "no /livox/lidar scan with more than 1000 points (got '$WIDTH')"
echo "smoke_bridge: a scan of $WIDTH points"

# the clock advances (seconds and nanoseconds: a slow machine may run the simulation slower than real time). Each
# `ros2 topic echo` gets 30 s and only its value lines count (the CLI may print notices, such as a lost message, first).
clock_now() {  # the sim time in seconds
  timeout 30 ros2 topic echo --no-lost-messages --once --csv --field clock /clock rosgraph_msgs/msg/Clock 2>/dev/null \
    | grep -E '^[0-9]+,[0-9]+$' | head -n 1 | awk -F, '{printf "%.3f", $1 + $2 / 1e9}'
}
T0=$(clock_now)
[ -n "$T0" ] || T0=$(clock_now)  # one more try
sleep 2
T1=$(clock_now)
python3 -c "import sys; sys.exit(0 if float('$T1' or 0) > float('$T0' or 0) > 0 else 1)" 2>/dev/null \
  || fail "/clock does not advance ($T0 -> $T1)"
echo "smoke_bridge: the clock runs ($T0 s -> $T1 s)"

# the workers (an empty array on scenarios without any)
timeout 30 ros2 topic echo --no-lost-messages --once /scenario/movers geometry_msgs/msg/PoseArray > /dev/null || fail "no /scenario/movers"
echo "smoke_bridge: /scenario/movers published"

# the arm controller active
for _ in $(seq 60); do
  timeout 15 ros2 control list_controllers 2>/dev/null | grep -E '^arm_controller.*active' > /dev/null && break
  sleep 1
done
timeout 15 ros2 control list_controllers 2>/dev/null | grep -E '^arm_controller.*active' > /dev/null || fail "arm_controller is not active"
echo "smoke_bridge: arm_controller active"

# the arm follows a 2 s goal: the shoulder pan 0.2 rad from where it is
JOINTS="[shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint]"
POSITIONS=$(timeout 30 ros2 topic echo --no-lost-messages --once --csv --field position /joint_states sensor_msgs/msg/JointState 2>/dev/null \
  | grep -m 1 "array('d'" | python3 -c '
import re, sys
# /joint_states: the four wheels, then the six arm joints in the profile order
values = [float(v) for v in re.findall(r"-?[0-9][0-9.]*(?:e[-+]?[0-9]+)?", sys.stdin.read().split("[", 1)[1])]
q = values[4:10]
q[0] += 0.2
print("[" + ", ".join(f"{v:.6f}" for v in q) + "]")
')
[[ "$POSITIONS" == \[* ]] || fail "no /joint_states"
RESULT=$(timeout 30 ros2 action send_goal /arm_controller/follow_joint_trajectory control_msgs/action/FollowJointTrajectory \
  "{trajectory: {joint_names: $JOINTS, points: [{positions: $POSITIONS, time_from_start: {sec: 2}}]}}" 2>&1)
echo "$RESULT" | grep -q SUCCEEDED || fail "the arm goal did not succeed: $(echo "$RESULT" | tail -n 3)"
echo "smoke_bridge: the arm followed a goal"

# /cmd_vel moves the base
position() {  # the base's x and y from /odom; CSV lines only
  timeout 30 ros2 topic echo --no-lost-messages --once --csv --field pose.pose.position /odom nav_msgs/msg/Odometry 2>/dev/null \
    | grep -E '^-?[0-9.e+-]+,-?[0-9.e+-]+,-?[0-9.e+-]+$' | head -n 1 | awk -F, '{print $1, $2}'
}
read -r X0 Y0 <<< "$(position)"
[ -n "$X0" ] || fail "no /odom"
ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}}" > /dev/null 2>&1 &
PUBLISHER=$!
MOVED=0
for _ in $(seq 20); do  # until the base has moved 0.3 m, at most 20 s of wall time
  sleep 1
  read -r X1 Y1 <<< "$(position)"
  [ -n "$X1" ] || continue  # a failed read is no motion
  MOVED=$(python3 -c "import math; print(f'{math.hypot($X1 - $X0, $Y1 - $Y0):.3f}')" 2>/dev/null) || MOVED=0
  python3 -c "import sys; sys.exit(0 if $MOVED > 0.3 else 1)" && break
done
kill $PUBLISHER 2>/dev/null
PUBLISHER=
python3 -c "import sys; sys.exit(0 if $MOVED > 0.3 else 1)" || fail "the base moved only $MOVED m under /cmd_vel"
echo "smoke_bridge: the base moved $MOVED m"

trap - EXIT
stop_launch
echo "smoke_bridge: all checks passed"
