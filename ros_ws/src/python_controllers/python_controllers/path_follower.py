import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from geometry_msgs.msg import PoseArray, Pose
import numpy as np
from rclpy.qos import QoSProfile, DurabilityPolicy
from scipy.spatial.transform import Rotation
from python_controllers.inverse_kinematics import inverse_kinematics  # Adjust path if needed

POINT_INTERVAL = 0.5 # seconds between each waypoint sent to sim

class CartesianPathFollower(Node):
    def __init__(self):
        super().__init__('cartesian_path_follower')

        # Publisher for joint trajectories
        self.traj_publisher = self.create_publisher(
            JointTrajectory, 'joint_cmds', 10
        )

        # Subscriber for Cartesian paths
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_subscriber = self.create_subscription(
            PoseArray, 'cartesian_path', self.path_callback, qos
        )

        # State: Track last joint angles for IK seeding
        self.last_joints = np.array([0.0, 0.0, 0.0, 0.0, 0.0])

        # Queued waypoints to replay one-at-a-time (sim reads only points[0])
        self._waypoints = []
        self._wp_index = 0
        self._replay_timer = None

        self.get_logger().info('Cartesian Path Follower initialized')

    def path_callback(self, msg: PoseArray):
        waypoints = []
        for pose in msg.poses:
            x = pose.position.x
            y = pose.position.y
            z = pose.position.z

            quat = [pose.orientation.x, pose.orientation.y,
                    pose.orientation.z, pose.orientation.w]
            R = Rotation.from_quat(quat).as_matrix()
            roll, pitch, yaw = Rotation.from_matrix(R).as_euler('xyz')

            result = inverse_kinematics(
                x, y, z, roll, pitch, yaw,
                q0=self.last_joints.tolist(),
                n_restarts=20
            )

            if result["success"]:
                self.last_joints = np.array([
                    result["shoulder_rotation"], result["shoulder_pitch"],
                    result["elbow"], result["wrist_pitch"], result["wrist_roll"]
                ])
                waypoints.append(self.last_joints.tolist() + [0.0])
            else:
                self.get_logger().warn(
                    f"IK failed for pose ({x}, {y}, {z}): {result['message']}"
                )

        if not waypoints:
            self.get_logger().error("No valid IK solutions; trajectory not published")
            return

        self.get_logger().info(f"Queued {len(waypoints)} waypoints for replay")

        # Stop any in-progress replay and start fresh
        if self._replay_timer is not None:
            self._replay_timer.cancel()
        self._waypoints = waypoints
        self._wp_index = 0
        self._replay_timer = self.create_timer(POINT_INTERVAL, self._replay_step)

    def _replay_step(self):
        if self._wp_index >= len(self._waypoints):
            self._replay_timer.cancel()
            self._replay_timer = None
            self.get_logger().info("Trajectory replay complete")
            return

        positions = self._waypoints[self._wp_index]
        self._wp_index += 1

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = [
            'shoulder_rotation', 'shoulder_pitch', 'elbow',
            'wrist_pitch', 'wrist_roll', 'gripper'
        ]
        point = JointTrajectoryPoint()
        point.positions = positions
        point.velocities = [0.0] * 6
        msg.points = [point]
        self.traj_publisher.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = CartesianPathFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()