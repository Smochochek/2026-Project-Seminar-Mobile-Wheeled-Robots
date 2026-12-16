import os
import sys
import time
import json
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from nav2_msgs.srv import ClearEntireCostmap
from rosgraph_msgs.msg import Clock
from nav2_msgs.action import NavigateThroughPoses
from tf_transformations import quaternion_from_euler


class ExperimentRunner(Node):
    def __init__(self, run_id=1, output_dir=None):
        super().__init__("experiment_runner")
        self.run_id = run_id
        self.output_dir = output_dir or os.getcwd()

        self.waypoints_xy = [
            (1.15, 0.0, 1.5708),
            (0.0, 1.15, 3.1416),
            (-1.15, 0.0, -1.5708),
            (0.0, -0.90, 0.0),
        ]

        self.current_wp_idx = 0
        self.waypoint_times = [None] * len(self.waypoints_xy)
        self.trajectory = []
        self.has_collision = False
        self.sim_time = 0.0
        self.start_sim_time = None
        self.status = "PENDING"

        self.clock_sub = self.create_subscription(Clock, "/clock", self.clock_callback, 10)
        self.gt_sub = self.create_subscription(PoseStamped, "/gt_pose", self.gt_callback, 10)
        self.col_sub = self.create_subscription(Bool, "/collision", self.col_callback, 10)
        self.init_pose_pub = self.create_publisher(PoseWithCovarianceStamped, "/initialpose", 10)
        self.reset_client = self.create_client(Empty, "/reset_robot")
        self.clear_global_costmap = self.create_client(ClearEntireCostmap, "/global_costmap/clear_entirely_global_costmap")
        self.clear_local_costmap = self.create_client(ClearEntireCostmap, "/local_costmap/clear_entirely_local_costmap")

        self.action_client = ActionClient(self, NavigateThroughPoses, "/navigate_through_poses")

    def clock_callback(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9

    def col_callback(self, msg):
        if msg.data:
            self.has_collision = True

    def gt_callback(self, msg):
        x = msg.pose.position.x
        y = msg.pose.position.y
        self.trajectory.append([x, y, self.sim_time])

        if self.start_sim_time is not None and self.current_wp_idx < len(self.waypoints_xy):
            target = self.waypoints_xy[self.current_wp_idx]
            dist = math.hypot(x - target[0], y - target[1])
            if dist <= 0.35:
                elapsed = self.sim_time - self.start_sim_time
                self.waypoint_times[self.current_wp_idx] = round(elapsed, 2)
                self.get_logger().info(f"Waypoint {self.current_wp_idx + 1} reached at {elapsed:.2f} s")
                self.current_wp_idx += 1

    def execute_run(self, timeout_sec=120.0):
        # 1. Reset robot pose in Webots
        if self.reset_client.wait_for_service(timeout_sec=2.0):
            req = Empty.Request()
            future = self.reset_client.call_async(req)
            rclpy.spin_until_future_complete(self, future, timeout_sec=1.5)
            self.get_logger().info("Robot pose reset completed.")

        # 2. Re-seed AMCL pose
        init_p = PoseWithCovarianceStamped()
        init_p.header.frame_id = "map"
        init_p.pose.pose.position.x = 0.0
        init_p.pose.pose.position.y = -1.25
        init_p.pose.pose.orientation.w = 1.0
        init_p.pose.covariance[0] = 0.01
        init_p.pose.covariance[7] = 0.01
        init_p.pose.covariance[35] = 0.01
        self.init_pose_pub.publish(init_p)

        # 3. Clear costmaps
        if self.clear_global_costmap.wait_for_service(timeout_sec=1.0):
            self.clear_global_costmap.call_async(ClearEntireCostmap.Request())
        if self.clear_local_costmap.wait_for_service(timeout_sec=1.0):
            self.clear_local_costmap.call_async(ClearEntireCostmap.Request())

        self.get_logger().info("Waiting for /navigate_through_poses action server...")
        if not self.action_client.wait_for_server(timeout_sec=40.0):
            self.get_logger().error("Action server /navigate_through_poses not available!")
            self.status = "ACTION_SERVER_TIMEOUT"
            self.save_results()
            return False

        # Wait for simulation clock
        while rclpy.ok() and self.sim_time <= 0.0:
            rclpy.spin_once(self, timeout_sec=0.1)

        time.sleep(1.0)
        self.start_sim_time = self.sim_time
        self.get_logger().info(f"Starting experiment {self.run_id} at sim_time = {self.sim_time:.2f}s")

        goal_msg = NavigateThroughPoses.Goal()
        for wx, wy, wyaw in self.waypoints_xy:
            p = PoseStamped()
            p.header.frame_id = "map"
            p.header.stamp.sec = 0
            p.header.stamp.nanosec = 0
            p.pose.position.x = wx
            p.pose.position.y = wy
            q = quaternion_from_euler(0, 0, wyaw)
            p.pose.orientation.x = q[0]
            p.pose.orientation.y = q[1]
            p.pose.orientation.z = q[2]
            p.pose.orientation.w = q[3]
            goal_msg.poses.append(p)

        goal_handle = None
        for attempt in range(25):
            send_goal_future = self.action_client.send_goal_async(goal_msg)
            rclpy.spin_until_future_complete(self, send_goal_future)
            handle = send_goal_future.result()
            if handle.accepted:
                goal_handle = handle
                self.get_logger().info("Navigation goal accepted. Driving through poses...")
                break
            else:
                self.get_logger().warn(f"Goal rejected on attempt {attempt + 1}, retrying in 1s...")
                time.sleep(1.0)

        if goal_handle is None:
            self.get_logger().error("Navigation goal rejected after all attempts!")
            self.status = "GOAL_REJECTED"
            self.save_results()
            return False

        result_future = goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            elapsed_sim = self.sim_time - self.start_sim_time
            if elapsed_sim > timeout_sec:
                self.get_logger().warn(f"Run timeout exceeded ({timeout_sec}s)!")
                self.status = "TIMEOUT"
                self.save_results()
                return False

        res = result_future.result()
        if res.status == 4:
            self.status = "SUCCEEDED"
            self.get_logger().info(f"Run {self.run_id} SUCCEEDED in {self.sim_time - self.start_sim_time:.2f} s!")
        else:
            self.status = f"FAILED_{res.status}"
            self.get_logger().warn(f"Run {self.run_id} finished with status {res.status}")

        self.save_results()
        return self.status == "SUCCEEDED"

    def save_results(self):
        total_time = (self.sim_time - self.start_sim_time) if self.start_sim_time else 0.0
        data = {
            "run_id": self.run_id,
            "status": self.status,
            "collision": self.has_collision,
            "total_time": round(total_time, 2),
            "waypoint_times": self.waypoint_times,
            "waypoints": [list(p[:2]) for p in self.waypoints_xy],
            "trajectory": self.trajectory,
        }
        os.makedirs(self.output_dir, exist_ok=True)
        out_file = os.path.join(self.output_dir, f"run_{self.run_id}.json")
        with open(out_file, "w") as f:
            json.dump(data, f, indent=2)
        self.get_logger().info(f"Results saved to {out_file}")


def main():
    rclpy.init()
    run_id = int(sys.argv[1]) if len(sys.argv) > 1 else 1
    output_dir = sys.argv[2] if len(sys.argv) > 2 else "/home/anvar/practices_ws/src/practice-06/results"
    runner = ExperimentRunner(run_id=run_id, output_dir=output_dir)
    try:
        runner.execute_run()
    finally:
        runner.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
