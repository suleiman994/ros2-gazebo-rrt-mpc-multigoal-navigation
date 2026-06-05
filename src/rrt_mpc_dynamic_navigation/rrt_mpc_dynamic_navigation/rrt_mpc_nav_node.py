import csv
import math
import time
from pathlib import Path as FilePath

import numpy as np

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path as RosPath
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, PoseStamped
from visualization_msgs.msg import Marker, MarkerArray
from gazebo_msgs.msg import ModelStates

from ament_index_python.packages import get_package_share_directory

from rrt_mpc_dynamic_navigation.map_loader import OccupancyGridMap
from rrt_mpc_dynamic_navigation.planning_world import PlanningWorld
from rrt_mpc_dynamic_navigation.rrt_planner import rrt_plan, path_length
from rrt_mpc_dynamic_navigation.sampling_mpc import SamplingMPC
from rrt_mpc_dynamic_navigation.plot_results import save_outputs


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class RRTMPCDynamicNavigation(Node):
    def __init__(self):
        super().__init__("rrt_mpc_dynamic_navigation")

        self.declare_parameter("map_yaml", "")
        self.declare_parameter("output_dir", "results")
        self.declare_parameter("run_name", "rrt_mpc_dynamic_run_01")
        self.declare_parameter("frame_id", "odom")

        self.declare_parameter("goals_x", [2.0, -1.5, 1.5])
        self.declare_parameter("goals_y", [0.0, 1.0, -1.0])

        self.declare_parameter("map_inflation_radius_m", 0.20)
        self.declare_parameter("goal_tolerance", 0.18)

        self.declare_parameter("rrt_max_iter", 4000)
        self.declare_parameter("rrt_step_size", 0.22)
        self.declare_parameter("rrt_goal_sample_rate", 0.25)
        self.declare_parameter("replan_period_s", 4.0)
        self.declare_parameter("path_block_check_period_s", 0.5)

        self.declare_parameter("model_obstacle_radius", 0.28)
        self.declare_parameter("scan_obstacle_radius", 0.12)
        self.declare_parameter("scan_max_range", 2.0)
        self.declare_parameter("scan_stride", 8)
        self.declare_parameter("use_scan_obstacles_in_mpc", False)

        self.declare_parameter("mpc_dt", 0.15)
        self.declare_parameter("mpc_horizon", 14)
        self.declare_parameter("mpc_max_v", 0.18)
        self.declare_parameter("mpc_max_w", 1.4)
        self.declare_parameter("mpc_safe_distance", 0.35)

        self.declare_parameter("timeout_s", 240.0)

        self.output_dir = FilePath(self.get_parameter("output_dir").value)
        self.run_name = self.get_parameter("run_name").value
        self.frame_id = self.get_parameter("frame_id").value

        goals_x = list(self.get_parameter("goals_x").value)
        goals_y = list(self.get_parameter("goals_y").value)

        if len(goals_x) != len(goals_y):
            raise RuntimeError("goals_x and goals_y must have the same length.")

        self.goals = [
            np.array([float(x), float(y)], dtype=float)
            for x, y in zip(goals_x, goals_y)
        ]

        map_yaml = self.get_parameter("map_yaml").value

        if map_yaml == "":
            tb3_nav_share = get_package_share_directory("turtlebot3_navigation2")
            map_yaml = str(FilePath(tb3_nav_share) / "map" / "map.yaml")

        self.occ_map = OccupancyGridMap.from_yaml(
            map_yaml,
            inflation_radius_m=float(self.get_parameter("map_inflation_radius_m").value),
            unknown_as_obstacle=True,
        )

        self.world = PlanningWorld(self.occ_map)

        self.mpc = SamplingMPC(
            dt=float(self.get_parameter("mpc_dt").value),
            horizon=int(self.get_parameter("mpc_horizon").value),
            max_v=float(self.get_parameter("mpc_max_v").value),
            max_w=float(self.get_parameter("mpc_max_w").value),
            safe_distance=float(self.get_parameter("mpc_safe_distance").value),
        )

        self.cmd_pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.path_pub = self.create_publisher(RosPath, "/rrt_mpc/path", 10)
        self.marker_pub = self.create_publisher(MarkerArray, "/rrt_mpc/markers", 10)

        self.odom_sub = self.create_subscription(Odometry, "/odom", self.odom_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, "/scan", self.scan_callback, 10)
        self.model_sub = self.create_subscription(ModelStates, "/gazebo/model_states", self.model_states_callback, 10)

        self.timer = self.create_timer(0.05, self.control_loop)
        self.marker_timer = self.create_timer(0.5, self.publish_markers)

        self.latest_pose = None
        self.latest_scan = None
        self.latest_min_scan = float("nan")

        self.model_obstacles = []
        self.scan_obstacles = []

        self.current_goal_idx = 0
        self.current_path = None
        self.current_plan = None

        self.start_time = time.time()
        self.last_replan_time = 0.0
        self.last_block_check_time = 0.0

        self.finished = False
        self.success = False
        self.saved = False

        self.trajectory = []
        self.cmd_log = []
        self.scan_log = []
        self.replan_events = []
        self.goal_events = []

        self.get_logger().info("RRT + Sampling MPC dynamic navigation started.")
        self.get_logger().info(f"Goals: {self.goals}")
        self.get_logger().info("Add obstacles in Gazebo. The MPC uses /scan and the planner uses detected Gazebo obstacle models.")

    def odom_callback(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation

        yaw = yaw_from_quaternion(q)
        self.latest_pose = np.array([float(p.x), float(p.y), yaw], dtype=float)

    def scan_callback(self, msg):
        self.latest_scan = msg

        ranges = np.array(msg.ranges, dtype=float)
        finite = ranges[np.isfinite(ranges)]
        finite = finite[finite > msg.range_min]

        if len(finite) > 0:
            self.latest_min_scan = float(np.min(finite))

        self.update_scan_obstacles(msg)

    def update_scan_obstacles(self, msg):
        if self.latest_pose is None:
            return

        x, y, yaw = self.latest_pose

        max_range = float(self.get_parameter("scan_max_range").value)
        radius = float(self.get_parameter("scan_obstacle_radius").value)
        stride = int(self.get_parameter("scan_stride").value)

        obstacles = []

        for i in range(0, len(msg.ranges), max(1, stride)):
            r = msg.ranges[i]

            if not np.isfinite(r):
                continue

            if r < msg.range_min or r > max_range:
                continue

            angle = msg.angle_min + i * msg.angle_increment + yaw

            px = x + r * math.cos(angle)
            py = y + r * math.sin(angle)

            obstacles.append({
                "center": np.array([px, py], dtype=float),
                "radius": radius,
                "velocity": np.array([0.0, 0.0], dtype=float),
                "source": "scan",
            })

        self.scan_obstacles = obstacles

    def model_states_callback(self, msg):
        radius = float(self.get_parameter("model_obstacle_radius").value)

        obstacles = []

        for name, pose, twist in zip(msg.name, msg.pose, msg.twist):
            lname = name.lower()

            ignore = [
                "turtlebot",
                "burger",
                "ground",
                "sun",
                "world",
                "camera",
            ]

            if any(s in lname for s in ignore):
                continue

            # Accept common manually inserted Gazebo objects.
            accept_keywords = [
                "obstacle",
                "box",
                "cylinder",
                "unit",
                "sphere",
            ]

            if not any(s in lname for s in accept_keywords):
                continue

            cx = float(pose.position.x)
            cy = float(pose.position.y)

            if not self.occ_map.in_bounds_world([cx, cy]):
                continue

            vx = float(twist.linear.x)
            vy = float(twist.linear.y)

            obstacles.append({
                "center": np.array([cx, cy], dtype=float),
                "radius": radius,
                "velocity": np.array([vx, vy], dtype=float),
                "source": name,
            })

        self.model_obstacles = obstacles

    def current_goal(self):
        if self.current_goal_idx >= len(self.goals):
            return None

        return self.goals[self.current_goal_idx]

    def publish_stop(self):
        msg = Twist()
        self.cmd_pub.publish(msg)

    def reached_current_goal(self):
        goal = self.current_goal()

        if goal is None or self.latest_pose is None:
            return False

        d = np.linalg.norm(self.latest_pose[:2] - goal)
        return d < float(self.get_parameter("goal_tolerance").value)

    def path_blocked(self):
        if self.current_path is None or len(self.current_path) < 2:
            return True

        self.world.set_dynamic_obstacles(self.model_obstacles)

        for i in range(1, len(self.current_path)):
            if not self.world.segment_is_free(self.current_path[i - 1], self.current_path[i]):
                return True

        return False

    def compute_replan(self, reason):
        if self.latest_pose is None:
            return False

        goal = self.current_goal()

        if goal is None:
            return False

        start = self.latest_pose[:2].copy()

        start_free = self.occ_map.nearest_free_world(start)
        goal_free = self.occ_map.nearest_free_world(goal)

        if start_free is None or goal_free is None:
            self.get_logger().error("Could not find free start or goal.")
            return False

        self.world.set_dynamic_obstacles(self.model_obstacles)

        result = rrt_plan(
            world=self.world,
            start=start_free,
            goal=goal_free,
            max_iter=int(self.get_parameter("rrt_max_iter").value),
            step_size=float(self.get_parameter("rrt_step_size").value),
            goal_sample_rate=float(self.get_parameter("rrt_goal_sample_rate").value),
            seed=7 + len(self.replan_events),
        )

        if not result["success"]:
            self.get_logger().error(f"RRT replanning failed. reason={reason}")
            self.publish_stop()
            return False

        self.current_plan = result
        self.current_path = result["path"]
        self.last_replan_time = time.time()

        ev = {
            "time": time.time() - self.start_time,
            "pose": start.copy(),
            "goal_index": self.current_goal_idx,
            "reason": reason,
            "planning_time": result["planning_time"],
            "path_length": result["path_length"],
            "tree_nodes": len(result["nodes"]),
        }

        self.replan_events.append(ev)

        self.get_logger().info(
            f"Replan #{len(self.replan_events)} "
            f"goal={self.current_goal_idx + 1}/{len(self.goals)} "
            f"reason={reason} "
            f"time={result['planning_time']*1000.0:.2f} ms "
            f"nodes={len(result['nodes'])} "
            f"path={result['path_length']:.3f} m"
        )

        self.publish_path()

        return True

    def publish_path(self):
        if self.current_path is None:
            return

        msg = RosPath()
        msg.header.frame_id = self.frame_id
        msg.header.stamp = self.get_clock().now().to_msg()

        for p in self.current_path:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(p[0])
            ps.pose.position.y = float(p[1])
            ps.pose.position.z = 0.03
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)

        self.path_pub.publish(msg)

    def publish_markers(self):
        arr = MarkerArray()

        # goals
        for i, g in enumerate(self.goals):
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "goals"
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD
            m.pose.position.x = float(g[0])
            m.pose.position.y = float(g[1])
            m.pose.position.z = 0.15
            m.pose.orientation.w = 1.0
            m.scale.x = 0.22
            m.scale.y = 0.22
            m.scale.z = 0.22

            if i < self.current_goal_idx:
                m.color.g = 1.0
                m.color.a = 0.4
            elif i == self.current_goal_idx:
                m.color.r = 1.0
                m.color.g = 0.7
                m.color.a = 0.9
            else:
                m.color.b = 1.0
                m.color.a = 0.6

            arr.markers.append(m)

        # detected model obstacles
        for i, obs in enumerate(self.model_obstacles):
            c = obs["center"]
            r = float(obs["radius"])

            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "model_obstacles"
            m.id = 1000 + i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose.position.x = float(c[0])
            m.pose.position.y = float(c[1])
            m.pose.position.z = 0.25
            m.pose.orientation.w = 1.0
            m.scale.x = 2 * r
            m.scale.y = 2 * r
            m.scale.z = 0.5
            m.color.r = 1.0
            m.color.g = 0.0
            m.color.b = 0.0
            m.color.a = 0.65
            arr.markers.append(m)

        self.marker_pub.publish(arr)

    def all_obstacles_for_mpc(self):
        # For stability, use Gazebo model obstacles by default.
        # Dense /scan points can make the MPC overly conservative and choose v=0.
        if bool(self.get_parameter("use_scan_obstacles_in_mpc").value):
            return self.model_obstacles + self.scan_obstacles
        return self.model_obstacles

    def control_loop(self):
        if self.finished:
            return

        if self.latest_pose is None:
            return

        elapsed = time.time() - self.start_time

        self.trajectory.append([
            self.latest_pose[0],
            self.latest_pose[1],
            self.latest_pose[2],
            elapsed,
            self.current_goal_idx,
        ])

        self.scan_log.append([
            elapsed,
            self.latest_min_scan,
        ])

        if elapsed > float(self.get_parameter("timeout_s").value):
            self.get_logger().warn("Timeout reached.")
            self.finished = True
            self.success = False
            self.publish_stop()
            self.save_results()
            return

        goal = self.current_goal()

        if goal is None:
            self.finished = True
            self.success = True
            self.publish_stop()
            self.save_results()
            return

        if self.reached_current_goal():
            self.goal_events.append({
                "time": elapsed,
                "goal_index": self.current_goal_idx,
                "position": self.latest_pose[:2].copy(),
            })

            self.get_logger().info(f"Reached goal {self.current_goal_idx + 1}/{len(self.goals)}")

            self.current_goal_idx += 1
            self.current_path = None
            self.current_plan = None

            if self.current_goal_idx >= len(self.goals):
                self.get_logger().info("All goals reached.")
                self.finished = True
                self.success = True
                self.publish_stop()
                self.save_results()
                return

            self.compute_replan("next_goal")
            return

        now = time.time()

        if self.current_path is None:
            ok = self.compute_replan("initial_or_missing_path")
            if not ok:
                self.publish_stop()
            return

        if now - self.last_block_check_time > float(self.get_parameter("path_block_check_period_s").value):
            self.last_block_check_time = now

            if self.path_blocked():
                self.get_logger().warn("Global path blocked by detected model obstacle. RRT replanning.")
                ok = self.compute_replan("path_blocked")
                if not ok:
                    self.publish_stop()
                    return

        if now - self.last_replan_time > float(self.get_parameter("replan_period_s").value):
            self.compute_replan("periodic_replan")

        v, w = self.mpc.compute_control(
            pose=self.latest_pose,
            path=self.current_path,
            goal=goal,
            obstacles=self.all_obstacles_for_mpc(),
        )

        cmd = Twist()
        cmd.linear.x = float(v)
        cmd.angular.z = float(w)
        self.cmd_pub.publish(cmd)

        self.cmd_log.append([
            elapsed,
            v,
            w,
        ])

    def save_results(self):
        if self.saved:
            return

        self.saved = True

        output_dir = FilePath(self.output_dir)
        output_dir.mkdir(parents=True, exist_ok=True)

        trajectory = np.array(self.trajectory, dtype=float)

        executed_path_length = 0.0

        if len(trajectory) > 1:
            executed_path_length = float(
                np.sum(np.linalg.norm(np.diff(trajectory[:, :2], axis=0), axis=1))
            )

        min_scan = float("nan")

        if len(self.scan_log) > 0:
            scan_arr = np.array(self.scan_log, dtype=float)
            min_scan = float(np.nanmin(scan_arr[:, 1]))

        cmd_smoothness = 0.0

        if len(self.cmd_log) > 1:
            cmd_arr = np.array(self.cmd_log, dtype=float)
            du = np.diff(cmd_arr[:, 1:3], axis=0)
            cmd_smoothness = float(np.sum(np.linalg.norm(du, axis=1) ** 2))

        avg_replan_time = 0.0

        if self.replan_events:
            avg_replan_time = float(np.mean([ev["planning_time"] for ev in self.replan_events]) * 1000.0)

        metrics = {
            "success": self.success,
            "goals_total": len(self.goals),
            "goals_reached": self.current_goal_idx if self.success else max(0, self.current_goal_idx),
            "replan_count": len(self.replan_events),
            "executed_path_length_m": f"{executed_path_length:.3f}",
            "minimum_lidar_range_m": f"{min_scan:.3f}",
            "cmd_smoothness": f"{cmd_smoothness:.6f}",
            "avg_replan_time_ms": f"{avg_replan_time:.3f}",
            "model_obstacles_detected_final": len(self.model_obstacles),
            "samples": len(trajectory),
        }

        with open(output_dir / f"{self.run_name}_trajectory.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["x", "y", "yaw", "t", "goal_index"])
            writer.writerows(self.trajectory)

        with open(output_dir / f"{self.run_name}_cmd_vel.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["t", "v", "omega"])
            writer.writerows(self.cmd_log)

        with open(output_dir / f"{self.run_name}_replans.csv", "w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["time", "x", "y", "goal_index", "reason", "planning_time_ms", "path_length", "tree_nodes"])

            for ev in self.replan_events:
                writer.writerow([
                    ev["time"],
                    ev["pose"][0],
                    ev["pose"][1],
                    ev["goal_index"],
                    ev["reason"],
                    ev["planning_time"] * 1000.0,
                    ev["path_length"],
                    ev["tree_nodes"],
                ])

        save_outputs(
            output_dir=output_dir,
            run_name=self.run_name,
            trajectory=self.trajectory,
            cmd_log=self.cmd_log,
            scan_log=self.scan_log,
            goals=self.goals,
            goal_events=self.goal_events,
            replan_events=self.replan_events,
            final_obstacles=self.model_obstacles,
            metrics=metrics,
        )

        print(f"Saved results in {output_dir}")


def main(args=None):
    rclpy.init(args=args)

    node = RRTMPCDynamicNavigation()

    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.1)

    except KeyboardInterrupt:
        print("Interrupted by user. Saving results...")

    finally:
        # Save first. Do not depend on ROS publishers/loggers during shutdown.
        try:
            node.save_results()
        except Exception as e:
            print(f"Failed to save results during shutdown: {e}")

        # Then try to stop the robot. If ROS context is already invalid, ignore.
        try:
            if rclpy.ok():
                node.publish_stop()
        except Exception as e:
            print(f"Failed to publish stop command during shutdown: {e}")

        try:
            node.destroy_node()
        except Exception:
            pass

        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == "__main__":
    main()
