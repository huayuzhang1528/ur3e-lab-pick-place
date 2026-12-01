# ur3e_pick_place: Part C, grasp planning and robot control

ENPM662 Project 2 (UR3e + Robotiq Hand-E picking and placing surgical instruments).
Part C plans the pick-and-place motion and drives the arm and gripper. It is built on Part A's
`ur3e_kinematics` package (IK, FK, Hand-E TCP offset).

Plan and background: [`docs/part_c/PART_C_PLAN.md`](../docs/part_c/PART_C_PLAN.md)

## Status

| | |
|---|---|
| Waypoints, planner, state machine | Done, 43 offline tests pass |
| Full cycle against a mock controller (no Gazebo) | Works |
| Full cycle in Gazebo, UR3e with **stub** gripper | Works: all 8 segments succeed, waypoints reached within 0.04 mm (0.32 mm at the lift) |
| Real Hand-E in Gazebo, ROS 2 Humble | **Works** with Part B's `enpm662_project2_sim`: the hemostat is grasped on its box joint, lifted and put down (see the top-level README) |
| Hemostat pick and place, video | Done in the project world; default `config/pick_place.yaml` matches it |

## The task

```
HOME -> pregrasp -> grasp -> [close] -> lift -> preplace -> place -> [open] -> retreat -> HOME
         (joint)    (line)             (line)   (joint)     (line)            (line)    (joint)
```

* **joint** segments: joint-space interpolation between two IK solutions (transit moves).
* **line** segments: the TCP moves in a straight vertical line; every point is solved with
  `ik_tcp_checked()` seeded from the previous point.
* Every segment uses quintic timing (zero velocity and acceleration at both ends). The robot
  stops at each waypoint, where the gripper acts.
* The tool points straight down. The yaw is the direction the fingers close in, set to the
  instrument axis + 90 deg. The planner picks yaw or yaw + 180 deg, whichever turns the
  wrist less.
* Safety: the planner fails, and nothing is sent, if any IK fails, a joint leaves its limits,
  two consecutive points differ by more than 5 deg, or a segment misses its goal. The node
  stops if the controller rejects a goal or returns an error, or if the gripper closes on
  nothing.

All task numbers are in [`config/pick_place.yaml`](config/pick_place.yaml), in the robot frame
`base` (= `base_link` turned 180 deg about z; in Gazebo, base (x, y) = world (-x, -y)).
Reach with the tool pointing down: about 0.45 m from the base axis at the 0.20 m transit
height, so keep instruments and trays within ~0.42 m.

## Files

| File | What it does | Needs ROS? |
|---|---|---|
| `ur3e_pick_place/grasp_poses.py` | Config loading, the six TCP waypoints | no |
| `ur3e_pick_place/planner.py` | Waypoints to timed joint trajectories, safety checks | no |
| `ur3e_pick_place/gripper.py` | `StubGripper` (logs only), `HandEGripper` (GripperCommand action) | Hand-E only |
| `ur3e_pick_place/pick_place_node.py` | State machine node, sends `FollowJointTrajectory` goals, writes the run log | yes |
| `ur3e_pick_place/mock_controller.py` | Stand-in arm controller for testing without Gazebo | yes |
| `ur3e_pick_place/plot_plan.py` | Plots a plan or a recorded run | no |
| `launch/mock.launch.py` | Mock controller + task | |
| `launch/sim.launch.py` | Gazebo: UR3e (`ur_simulation_gz`) + task, stub gripper | |
| `launch/sim_hande.launch.py` | **Placeholder** Gazebo with a Hand-E, until Part B's version | |
| `urdf/ur3e_hande_gz.urdf.xacro`, `config/ur3e_hande_controllers.yaml` | **Placeholder** UR3e + Hand-E model and controllers | |
| `worlds/pick_place.sdf` | Ground, a 25 mm cube as the instrument, a tray plate | |
| `test/test_planning.py` | Offline tests | no |

## Run in the project world (ROS 2 Humble, course Docker)

See the top-level README: start `ros2 launch enpm662_project2_sim project2.launch.py`, then
`ros2 run ur3e_pick_place pick_place --ros-args -p use_sim_time:=true -p gripper:=hande`.

## Original standalone setup (ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04)

```bash
sudo apt install ros-jazzy-ur-simulation-gz      # UR3e description, controllers, Gazebo sim
mkdir -p ~/enpm662_ws/src && cd ~/enpm662_ws/src
git clone -b part-c-grasping https://github.com/huayuzhang1528/enpm662-project2.git
cd ~/enpm662_ws && colcon build --symlink-install && source install/setup.bash
```

## Test and simulate

```bash
# 1. Offline tests: reachability on a grid, smooth joints, straight vertical moves
python3 -m pytest src/enpm662-project2/ur3e_pick_place/test

# 2. Plot the planned cycle (writes plan.png)
ros2 run ur3e_pick_place plot_plan

# 3. Whole ROS pipeline against the mock controller (no Gazebo)
ros2 launch ur3e_pick_place mock.launch.py log_dir:=/tmp/pp_run
ros2 run ur3e_pick_place plot_plan --run /tmp/pp_run         # writes /tmp/pp_run/run.png

# 4. Gazebo, UR3e with stub gripper (Gazebo stays open after the task; Ctrl+C to quit)
ros2 launch ur3e_pick_place sim.launch.py                    # launch_rviz:=true for RViz
```

Without a gripper mounted, the flange stops 156.5 mm (the Hand-E TCP offset) above the red
cube and the stub gripper only logs open/close. Each run writes `measured.csv` (joint angles
and finger position over time) and `events.csv` (segments and gripper events) to `log_dir`
(default `~/.ros/ur3e_pick_place/<date-time>`).

Launch arguments: `config:=<task yaml>`, `log_dir:=<dir>`, `start_task:=false` (simulation
only; then `ros2 run ur3e_pick_place pick_place --ros-args -p use_sim_time:=true`),
`gazebo_gui:=false`.

## Interface with Part B (Hand-E)

What Part C expects from the gripper setup. Change `config/pick_place.yaml` if Part B differs.

| Item | Part C assumes |
|---|---|
| Gripper action | `/gripper_controller/gripper_cmd`, `control_msgs/action/GripperCommand` |
| Command | finger joint position: open `0.025` m (50 mm gap), closed `0.0` m, `max_effort` 60 N |
| Joint states | `robotiq_hande_left_finger_joint` published on `/joint_states` (used to check the grasp) |
| Arm controller | `/scaled_joint_trajectory_controller/follow_joint_trajectory` (default of the node parameter `controller_action`, as in the course setup and on the real robot) |
| TCP | 156.5 mm from `tool0` along tool z (Part A `HANDE_TCP_Z`); `robotiq_hande_end` in the Hand-E URDF |
| Finger closing direction | tool x-axis |
| Robot placement | course table: robot base at world z = 0.766 m, table top at base z = +6.75 mm (`table_z`) |

To test with Part B's gripper: start their simulation, then run the node with
`-p gripper:=hande -p use_sim_time:=true`.

### Placeholder Hand-E (`sim_hande.launch.py`)

Uses [robotiq_hande_description](https://github.com/macmacal/robotiq_hande_description)
(`humble-devel`; the same files are on `main` under `Robotiq_HandE/`). Notes for Part B:

* The package's own `ros2_control` block is for the real driver or mock hardware; the
  placeholder xacro replaces it with `gz_ros2_control/GazeboSimSystem`.
* The right finger is a mimic joint. Gazebo's default physics (DART) cannot simulate mimic
  joints, so the world uses `bullet-featherstone`.
* `launch_ros` cannot parse the Hand-E xacro output as a plain parameter (its comments contain
  `: `), so the launch wraps it in `ParameterValue(..., value_type=str)`.
* Known issue: the fingers open and close on command, but during a grasp they sometimes do not
  close on the cube. Not debugged further; this is Part B's model.

## Reused code

* Part A `ur3e_kinematics`: `ik_tcp_checked`, `fk_tcp`, `azimuth_seed`, `tcp_goal_to_flange`,
  `HOME`, `JOINT_NAMES`, `wrap`, `within_limits`.
* Rishi Mehta's [curve tracer](https://github.com/rishimehta17/Project_2_Example_ur3e_curve_tracer):
  the pattern of building `JointTrajectoryPoint`s and sending one `FollowJointTrajectory` goal.
* `ur_simulation_gz`: the Gazebo UR3e and its controller configuration.
