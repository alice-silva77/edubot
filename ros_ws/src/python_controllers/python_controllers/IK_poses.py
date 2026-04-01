import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from python_controllers.inverse_kinematics import inverse_kinematics


POSES = [
    dict(x= 0.20, y= 0.20, z= 0.20,
         roll=0.0, pitch=1.57, yaw=0.65,
         gripper=-np.pi,
         label="Pose 1"),

    dict(x=-0.20, y= 0.10, z= 0.40,
         roll=0.0, pitch=0.0, yaw=-1.57,
         gripper=-np.pi,
         label="Pose 2"),

    dict(x= 0.00, y= 0.0, z= 0.40,
         roll=0.0, pitch=-0.785, yaw=1.57,
         gripper=-np.pi,
         label="Pose 3"),

    dict(x= 0.00, y= 0.0452, z= 0.45,
         roll=-0.785, pitch=0.0, yaw=3.141,
         gripper=-np.pi,
         label="Pose 4"),
]

# Seconds the robot holds each pose before moving to the next
DWELL_TIME = 10.0

# IK restarts
IK_RESTARTS = 12

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]

# Publisher of the IK for all four poses, visited sequentially with a delay in between

class FourPoses(Node):
    def __init__(self):
        super().__init__('four_poses')

        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all four poses...')
        self._steps = self._compute_all_ik()

        if not self._steps:
            self.get_logger().error('No IK solutions found.')
            return

        self.get_logger().info(
            f'IK ready. Will visit {len(self._steps)} poses, '
            f'{DWELL_TIME:.1f} s each.'
        )

        self._index = 0
        self._timer = self.create_timer(0.5, self._step) 


    def _compute_all_ik(self):
        steps = []
        last_q = [0.0] * 5

        for i, pose in enumerate(POSES):
            result = inverse_kinematics(
                pose['x'], pose['y'], pose['z'],
                pose['roll'], pose['pitch'], pose['yaw'],
                q0=last_q,
                n_restarts=IK_RESTARTS,
            )

            status = 'OK' if result['success'] else 'WARN (best-effort)'
            self.get_logger().info(
                f"  [{pose['label']}] IK {status} — "
                f"pos_err={result['position_error']*1000:.2f} mm  "
                f"rot_err={result['orientation_error']:.4f} rad"
            )
            if not result['success']:
                self.get_logger().warn(
                    f"    {result['message']}"
                )

            joints = [
                result['shoulder_rotation'],
                result['shoulder_pitch'],
                result['elbow'],
                result['wrist_pitch'],
                result['wrist_roll'],
                pose['gripper'],
            ]
            steps.append({'joints': joints, 'label': pose['label']})
            last_q = joints[:5]

        return steps

    # ----------------------------------------------------------

    def _step(self):
        self._timer.cancel()

        if self._index >= len(self._steps):
            self.get_logger().info('All four poses visited.')
            return

        step = self._steps[self._index]
        self._index += 1

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions  = step['joints']
        point.velocities = [0.0] * 6
        msg.points = [point]

        self._pub.publish(msg)
        self.get_logger().info(
            f"Moving to {step['label']}  "
            f"({self._index}/{len(self._steps)})  —  "
            f"joints: [{', '.join(f'{v:.3f}' for v in step['joints'][:5])}]"
        )

        if self._index < len(self._steps):
            self._timer = self.create_timer(DWELL_TIME, self._step)


def main(args=None):
    rclpy.init(args=args)
    node = FourPoses()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()