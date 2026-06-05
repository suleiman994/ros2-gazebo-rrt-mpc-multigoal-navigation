# ROS2 Gazebo RRT + MPC Multi-Goal Navigation

<p align="center">
  <img src="results/rrt_mpc_dynamic_run_01_animation.gif" width="700">
</p>

This project implements a complete mobile robot navigation pipeline in ROS2 Humble and Gazebo using:

* **RRT** as a global planner
* **Sampling MPC** as a local predictive controller
* **Multi-goal navigation**
* **Gazebo obstacle handling**
* **Online replanning**
* **TurtleBot3 in Gazebo**
* **Metrics, plots, CSV logs, and GIF animation**

The robot moves through multiple goals while using RRT to generate global reference paths and MPC to generate velocity commands.

---

## Project Idea

The goal of this project is to combine global motion planning and local predictive control.

```text
Known map / Gazebo world
        ↓
Multiple goals
        ↓
RRT global planner
        ↓
Reference path
        ↓
Sampling MPC local controller
        ↓
/cmd_vel
        ↓
TurtleBot3 in Gazebo
        ↓
Metrics + plots + animation
```

The robot must move from its starting position to a sequence of goals:

```text
start → goal 1 → goal 2 → goal 3
```

For each goal:

```text
RRT computes a global path
MPC follows the path locally
Robot moves using /cmd_vel
If the global path is blocked, RRT replans
```

---

## Why RRT + MPC?

RRT and MPC solve different problems.

| Component  | Role                        |
| ---------- | --------------------------- |
| RRT        | Global path planner         |
| MPC        | Local predictive controller |
| Gazebo     | Robot simulation            |
| TurtleBot3 | Mobile robot platform       |
| `/cmd_vel` | Velocity command interface  |

---

## RRT Role

RRT is used as the **global planner**.

It answers:

```text
What is the global path from the robot's current pose to the current goal?
```

RRT generates a sequence of waypoints:

```text
p0 → p1 → p2 → ... → goal
```

RRT does not control the robot directly.

It does not publish velocity commands.

It only generates a collision-free reference path.

---

## Does RRT Know the Environment?

Yes, but not by itself.

RRT does not build the map.

It uses:

```text
1. A known static occupancy map
2. Detected Gazebo obstacle models
```

The static map is loaded from TurtleBot3 Navigation2:

```text
turtlebot3_navigation2/map/map.yaml
```

The planner checks whether a sampled point or segment is collision-free using the known map and detected obstacles.

If a Gazebo model name contains one of these keywords:

```text
box
obstacle
cylinder
unit
sphere
```

the node treats it as an obstacle.

---

## RRT Mathematical Concept

At each iteration, RRT samples a random point:

```text
q_rand
```

Then it finds the nearest node in the tree:

```text
q_near = argmin ||q_i - q_rand||
```

Then it extends the tree by one step:

```text
q_new = q_near + step_size * (q_rand - q_near) / ||q_rand - q_near||
```

The edge is accepted only if:

```text
segment(q_near, q_new) is collision-free
```

If `q_new` is close enough to the goal and the connection is collision-free, the planner returns a path.

---

## MPC Role

MPC is used as the **local controller / local planner**.

RRT gives a path, but the robot cannot execute a path directly.

TurtleBot3 needs velocity commands:

```text
linear velocity  v
angular velocity omega
```

These are sent through:

```text
/cmd_vel
```

The MPC decides the best velocity command at every control step.

---

## Sampling MPC Concept

This project uses a sampling-based MPC.

Instead of solving a heavy nonlinear optimization problem with a solver, it samples many candidate controls:

```text
(v, omega)
```

For each candidate control, it predicts the robot motion over a short horizon.

The robot model is:

```text
x_next     = x + v cos(theta) dt
y_next     = y + v sin(theta) dt
theta_next = theta + omega dt
```

Then it computes a cost.

The MPC chooses the control with the lowest cost and sends it to `/cmd_vel`.

---

## MPC Cost Function

The MPC cost includes:

```text
path tracking error
goal progress
heading error
obstacle penalty
control effort
control smoothness
```

Conceptually:

```text
J =
path tracking cost
+ goal tracking cost
+ heading cost
+ obstacle avoidance cost
+ control effort
+ smoothness cost
- progress reward
```

The objective is:

```text
Follow the RRT path
Move toward the local goal
Avoid obstacles
Generate smooth velocity commands
```

---

## Why Not Use RRT Alone?

RRT alone is not enough because:

```text
It only gives a path
It does not generate /cmd_vel
It ignores velocity limits
It does not directly control the robot
Its path can be rough
```

A controller is needed to execute the path.

---

## Why Not Use MPC Alone?

MPC alone is also not enough for long-range navigation.

MPC has a short prediction horizon.

It can handle local motion, but it may fail when the goal is behind a wall or far away.

RRT provides the global direction.

MPC handles the local motion.

```text
RRT = global planning
MPC = local control
```

Together:

```text
RRT gives the global path
MPC follows it smoothly
```

---

## System Architecture

```text
/odom
  ↓
current robot pose
  ↓
RRT global planner
  ↓
global reference path
  ↓
Sampling MPC
  ↓
/cmd_vel
  ↓
TurtleBot3 motion
  ↓
/scan + /gazebo/model_states
  ↓
metrics + obstacle awareness
```

---

## ROS2 Topics Used

| Topic                  | Message Type                     | Purpose                                         |
| ---------------------- | -------------------------------- | ----------------------------------------------- |
| `/odom`                | `nav_msgs/Odometry`              | Robot pose feedback                             |
| `/scan`                | `sensor_msgs/LaserScan`          | Safety metric and optional local obstacle input |
| `/cmd_vel`             | `geometry_msgs/Twist`            | Velocity command                                |
| `/gazebo/model_states` | `gazebo_msgs/ModelStates`        | Detect Gazebo obstacle models                   |
| `/rrt_mpc/path`        | `nav_msgs/Path`                  | Publish RRT reference path                      |
| `/rrt_mpc/markers`     | `visualization_msgs/MarkerArray` | Visualize goals and obstacles                   |

---

## Important Design Decision

Initially, all `/scan` points were used inside the MPC as obstacles.

This made the MPC too conservative.

The robot did not move because the MPC considered many nearby laser points as dangerous and selected:

```text
v = 0
omega = 0
```

The stable configuration is:

```text
use_scan_obstacles_in_mpc = False
```

In this configuration:

```text
/scan is recorded as a safety metric
Gazebo model obstacles are used by the planner and MPC
```

This allowed the robot to move successfully.

---

## Multi-Goal Navigation

The robot receives a list of goals:

```text
Goal 1 = (2.0, 0.0)
Goal 2 = (-1.5, 0.8)
Goal 3 = (0.0, 0.0)
```

The robot executes:

```text
start → goal 1 → goal 2 → goal 3
```

When the robot reaches one goal, the system automatically switches to the next goal and runs RRT again.

Example log:

```text
Replan #1 goal=1/3 reason=initial_or_missing_path
Reached goal 1/3
Replan #2 goal=2/3 reason=next_goal
Reached goal 2/3
Replan #3 goal=3/3 reason=next_goal
```

---

## Replanning

Replanning can happen when:

```text
A new goal starts
The current path is blocked
A periodic replanning trigger occurs
```

For clean experiments, periodic replanning can be disabled by using:

```text
replan_period_s = 999.0
```

This makes replanning happen mainly when a goal changes or a path becomes blocked.

---

## Dynamic Obstacles

Gazebo obstacles can be inserted manually in Gazebo.

Use:

```text
Gazebo → Insert → Box
Gazebo → Insert → Cylinder
```

The obstacle model should contain one of these words in its name:

```text
box
obstacle
cylinder
unit
sphere
```

The node reads Gazebo models from:

```text
/gazebo/model_states
```

and treats detected obstacle models as Gazebo obstacles.

---

## Main Challenges

### 1. RRT Path Roughness

RRT paths are random and can be rough.

The MPC must track a path that may not be smooth.

---

### 2. MPC Conservativeness

If obstacle costs are too strong or laser points are used directly, the MPC may stop the robot.

This was solved by disabling dense scan obstacles inside the MPC:

```text
use_scan_obstacles_in_mpc = False
```

---

### 3. Dynamic Obstacles

Gazebo obstacles require prediction.

The MPC uses obstacle positions and velocities from Gazebo model states when available.

---

### 4. Replanning Frequency

If replanning happens too often, the robot behavior becomes unstable.

If replanning happens too rarely, the path may become outdated.

---

### 5. Gazebo Model Naming

The planner detects obstacle models based on name keywords.

If the Gazebo model name does not contain an accepted keyword, the planner may ignore it as a model obstacle.

---

## Experimental Result

The system successfully reached the first two goals and replanned for the third goal.

Example run:

```text
Replan #1 goal=1/3 reason=initial_or_missing_path time=47.64 ms nodes=149 path=6.387 m
Reached goal 1/3
Replan #2 goal=2/3 reason=next_goal time=13.38 ms nodes=35 path=4.124 m
Reached goal 2/3
Replan #3 goal=3/3 reason=next_goal time=6.93 ms nodes=21 path=2.088 m
```

This shows:

```text
RRT planned paths for multiple goals
MPC generated valid velocity commands
The robot moved in Gazebo
The goal manager switched goals automatically
```

---

## Visual Results

### Animation

<p align="center">
  <img src="results/rrt_mpc_dynamic_run_01_animation.gif" width="700">
</p>

### Executed Trajectory

<p align="center">
  <img src="results/rrt_mpc_dynamic_run_01_trajectory.png" width="700">
</p>

### MPC Velocity Commands

<p align="center">
  <img src="results/rrt_mpc_dynamic_run_01_cmd_vel.png" width="700">
</p>

### Minimum LiDAR Range

<p align="center">
  <img src="results/rrt_mpc_dynamic_run_01_min_scan.png" width="700">
</p>

---

## Metrics Recorded

The project saves:

```text
success
goals_total
goals_reached
replan_count
executed_path_length_m
minimum_lidar_range_m
cmd_smoothness
avg_replan_time_ms
model_obstacles_detected_final
samples
```

Metric meaning:

| Metric                           | Meaning                                   |
| -------------------------------- | ----------------------------------------- |
| `success`                        | Whether all goals were reached            |
| `goals_total`                    | Number of target goals                    |
| `goals_reached`                  | Number of goals reached                   |
| `replan_count`                   | Number of RRT replanning events           |
| `executed_path_length_m`         | Total robot traveled distance             |
| `minimum_lidar_range_m`          | Closest LiDAR obstacle distance           |
| `cmd_smoothness`                 | Smoothness of velocity commands           |
| `avg_replan_time_ms`             | Average RRT planning time                 |
| `model_obstacles_detected_final` | Number of Gazebo obstacle models detected |
| `samples`                        | Number of recorded trajectory samples     |

---

## Output Files

The project generates:

```text
results/rrt_mpc_dynamic_run_01_summary.txt
results/rrt_mpc_dynamic_run_01_trajectory.csv
results/rrt_mpc_dynamic_run_01_cmd_vel.csv
results/rrt_mpc_dynamic_run_01_replans.csv
results/rrt_mpc_dynamic_run_01_trajectory.png
results/rrt_mpc_dynamic_run_01_cmd_vel.png
results/rrt_mpc_dynamic_run_01_min_scan.png
results/rrt_mpc_dynamic_run_01_animation.gif
```

---

## Project Structure

```text
ros2-gazebo-rrt-mpc-dynamic-navigation/
│
├── README.md
├── requirements.txt
├── .gitignore
│
├── src/
│   └── rrt_mpc_dynamic_navigation/
│       ├── package.xml
│       ├── setup.py
│       └── rrt_mpc_dynamic_navigation/
│           ├── __init__.py
│           ├── map_loader.py
│           ├── planning_world.py
│           ├── rrt_planner.py
│           ├── sampling_mpc.py
│           ├── plot_results.py
│           └── rrt_mpc_nav_node.py
│
└── results/
    ├── rrt_mpc_dynamic_run_01_animation.gif
    ├── rrt_mpc_dynamic_run_01_trajectory.png
    ├── rrt_mpc_dynamic_run_01_cmd_vel.png
    ├── rrt_mpc_dynamic_run_01_min_scan.png
    └── ...
```

---

## Requirements

ROS2:

```text
ROS2 Humble
Gazebo Classic
TurtleBot3 Gazebo
TurtleBot3 Navigation2 maps
RViz2
```

Python:

```text
numpy
matplotlib
pillow
pyyaml
```

Install Python dependencies:

```bash
pip install -r requirements.txt
```

---

## Build

From the workspace root:

```bash
cd ~/Desktop/Projects/github_project/ros2-gazebo-rrt-mpc-dynamic-navigation

source /opt/ros/humble/setup.bash

python3 -m py_compile src/rrt_mpc_dynamic_navigation/rrt_mpc_dynamic_navigation/*.py

colcon build --packages-select rrt_mpc_dynamic_navigation

source install/setup.bash
```

Check executable:

```bash
ros2 pkg executables rrt_mpc_dynamic_navigation
```

Expected:

```text
rrt_mpc_dynamic_navigation rrt_mpc_nav
```

---

## Run Gazebo

Terminal 1:

```bash
source /opt/ros/humble/setup.bash
export TURTLEBOT3_MODEL=burger

ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
```

---

## Run RViz

Terminal 2:

```bash
source /opt/ros/humble/setup.bash
rviz2
```

Recommended RViz displays:

```text
Fixed Frame = odom
Add → Path → /rrt_mpc/path
Add → MarkerArray → /rrt_mpc/markers
Add → LaserScan → /scan
Add → Odometry → /odom
```

---

## Run RRT + MPC Navigation

Terminal 3:

```bash
cd ~/Desktop/Projects/github_project/ros2-gazebo-rrt-mpc-dynamic-navigation

source /opt/ros/humble/setup.bash
source install/setup.bash
export TURTLEBOT3_MODEL=burger

ros2 run rrt_mpc_dynamic_navigation rrt_mpc_nav \
  --ros-args \
  -p output_dir:=results \
  -p run_name:=rrt_mpc_dynamic_run_01 \
  -p goals_x:="[2.0, -1.5, 0.0]" \
  -p goals_y:="[0.0, 0.8, 0.0]" \
  -p rrt_max_iter:=4000 \
  -p rrt_step_size:=0.22 \
  -p rrt_goal_sample_rate:=0.25 \
  -p replan_period_s:=999.0 \
  -p mpc_horizon:=10 \
  -p mpc_max_v:=0.16 \
  -p mpc_max_w:=1.4 \
  -p mpc_safe_distance:=0.25 \
  -p use_scan_obstacles_in_mpc:=False
```

---

## Command Explanation

```text
output_dir:
    Directory where results are saved.

run_name:
    Prefix for all output files.

goals_x, goals_y:
    Multi-goal sequence.

rrt_max_iter:
    Maximum number of RRT samples.

rrt_step_size:
    RRT extension step size.

rrt_goal_sample_rate:
    Probability of sampling the goal directly.

replan_period_s:
    Periodic replanning interval.
    999.0 almost disables periodic replanning.

mpc_horizon:
    Prediction horizon length.

mpc_max_v:
    Maximum linear velocity.

mpc_max_w:
    Maximum angular velocity.

mpc_safe_distance:
    Local safety distance used in MPC.

use_scan_obstacles_in_mpc:
    If False, scan is used for metrics only.
    If True, scan points are used as local obstacles.
```

---

## Check Results

After the run finishes or after pressing `Ctrl+C` once:

```bash
ls -lh results
cat results/rrt_mpc_dynamic_run_01_summary.txt

xdg-open results/rrt_mpc_dynamic_run_01_animation.gif
xdg-open results/rrt_mpc_dynamic_run_01_trajectory.png
xdg-open results/rrt_mpc_dynamic_run_01_cmd_vel.png
xdg-open results/rrt_mpc_dynamic_run_01_min_scan.png

cat results/rrt_mpc_dynamic_run_01_replans.csv
```

---

## Main Takeaway

This project demonstrates a complete navigation pipeline:

```text
RRT generates the global path.
Sampling MPC follows the path and generates velocity commands.
The goal manager moves the robot through multiple goals.
Gazebo provides simulation and obstacle models.
ROS2 topics connect planning, control, sensing, and execution.
```

The key idea is:

```text
RRT alone cannot control the robot.
MPC alone is weak for long-range navigation.
RRT + MPC combines global planning with local predictive control.
```

---

## Author

Suleiman Diabat
