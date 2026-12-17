import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped, PoseStamped
from std_msgs.msg import Bool
from std_srvs.srv import Empty
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from tf2_ros import TransformBroadcaster
from tf_transformations import quaternion_from_matrix


class GroundTruth:
    def init(self, webots_node, properties):
        self.supervisor = webots_node.robot
        self.robot = self.supervisor.getFromDef("TURTLEBOT")
        if self.robot is None:
            raise RuntimeError("The scene must contain DEF TURTLEBOT")

        if not rclpy.ok():
            rclpy.init(args=None)
        self.node = rclpy.create_node("ground_truth")
        self.clock_publisher = self.node.create_publisher(Clock, "/clock", 10)
        self.broadcaster = TransformBroadcaster(self.node)
        self.collision_pub = self.node.create_publisher(Bool, "/collision", 10)
        self.gt_pose_pub = self.node.create_publisher(PoseStamped, "/gt_pose", 10)

        self.reset_srv = self.node.create_service(Empty, "/reset_robot", self.reset_callback)

        self.robot.enableContactPointsTracking(10, includeDescendants=True)

    def reset_callback(self, request, response):
        trans_field = self.robot.getField("translation")
        rot_field = self.robot.getField("rotation")
        if trans_field and rot_field:
            trans_field.setSFVec3f([0.0, -1.25, 0.0])
            rot_field.setSFRotation([0.0, 0.0, 1.0, 0.0])
            self.robot.resetPhysics()
            self.node.get_logger().info("Robot pose reset to (0.0, -1.25, 0.0)!")
        return response

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        stamp = Time(seconds=self.supervisor.getTime()).to_msg()
        self.clock_publisher.publish(Clock(clock=stamp))

        pose = np.array(self.robot.getPose()).reshape(4, 4)
        quaternion = quaternion_from_matrix(pose)

        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id = "map"
        transform.child_frame_id = "base_link_gt"
        transform.transform.translation.x = float(pose[0, 3])
        transform.transform.translation.y = float(pose[1, 3])
        transform.transform.translation.z = float(pose[2, 3])
        transform.transform.rotation.x = float(quaternion[0])
        transform.transform.rotation.y = float(quaternion[1])
        transform.transform.rotation.z = float(quaternion[2])
        transform.transform.rotation.w = float(quaternion[3])
        self.broadcaster.sendTransform(transform)

        gt_pose = PoseStamped()
        gt_pose.header.stamp = stamp
        gt_pose.header.frame_id = "map"
        gt_pose.pose.position.x = float(pose[0, 3])
        gt_pose.pose.position.y = float(pose[1, 3])
        gt_pose.pose.position.z = float(pose[2, 3])
        gt_pose.pose.orientation.x = float(quaternion[0])
        gt_pose.pose.orientation.y = float(quaternion[1])
        gt_pose.pose.orientation.z = float(quaternion[2])
        gt_pose.pose.orientation.w = float(quaternion[3])
        self.gt_pose_pub.publish(gt_pose)

        collision = False
        contacts = self.robot.getContactPoints(includeDescendants=True)
        for cp in contacts:
            pt = cp.getPoint()
            if pt[2] > 0.02:
                collision = True
                break
        self.collision_pub.publish(Bool(data=collision))
