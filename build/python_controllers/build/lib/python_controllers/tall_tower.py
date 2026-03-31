import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from python_controllers.inverse_kinematics import inverse_kinematics

# ============================================================
#  Tune these for your setup
# ============================================================

GRIPPER_OPEN   = np.pi / 6
GRIPPER_CLOSED = np.pi / 13

# Pick location — fixed for every cube
PICK_X, PICK_Y, PICK_Z = 0.00, 0.19, 0.038

# Place location — base; each cube goes one VER_STEP higher
PLACE_X, PLACE_Y, PLACE_Z = 0.09, 0.15, 0.0403

VER_STEP = 0.021

# Safe transit height
APPROACH_Z = 0.20

NUM_CUBES = 8

MOVE_INTERVAL  = 1.3
DWELL_INTERVAL = 1.8

IK_RESTARTS = 12

# ============================================================

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]


def _wp(x, y, z, gripper, interval=MOVE_INTERVAL):
    return dict(x=x, y=y, z=z, gripper=gripper, interval=interval)


def _dwell(x, y, z, gripper):
    return _wp(x, y, z, gripper, interval=DWELL_INTERVAL)


# ============================================================
#  Waypoint sequence — one pick-and-place cycle per cube
# ============================================================

WAYPOINTS_SPEC = []
for _n in range(NUM_CUBES):
    _place_z = PLACE_Z + _n * VER_STEP
    WAYPOINTS_SPEC += [
        _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),    # above pick
        _wp   (PICK_X,  PICK_Y,  PICK_Z,     GRIPPER_OPEN),    # lower to cube
        _dwell(PICK_X,  PICK_Y,  PICK_Z,     GRIPPER_CLOSED),  # grasp
        _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED),  # lift
        _dwell(PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED),  # transit
        _wp   (PLACE_X, PLACE_Y, _place_z,   GRIPPER_CLOSED),  # lower to level
        _dwell(PLACE_X, PLACE_Y, _place_z,   GRIPPER_OPEN),    # release
        _wp   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),    # lift away
    ]


class PickAndPlace(Node):
    def __init__(self):
        super().__init__('pick_and_place')

        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all waypoints...')
        self._steps = self._compute_all_ik(WAYPOINTS_SPEC)

        if not self._steps:
            self.get_logger().error('No valid IK solutions — check positions.')
            return

        self.get_logger().info(
            f'IK ready: {len(self._steps)} steps. Starting tall tower.'
        )

        self._index = 0
        self._timer = self.create_timer(WAYPOINTS_SPEC[0]['interval'], self._step)

    def _compute_all_ik(self, specs):
        steps = []
        last_q = [0.0] * 5

        for i, wp in enumerate(specs):
            result = inverse_kinematics(
                wp['x'], wp['y'], wp['z'],
                0.0, 0.0, 0.0,
                q0=last_q,
                w_rot=0.0,
                n_restarts=IK_RESTARTS,
            )

            if not result['success']:
                self.get_logger().warn(
                    f"IK failed for waypoint {i} "
                    f"({wp['x']:.3f}, {wp['y']:.3f}, {wp['z']:.3f}): "
                    f"{result['message']}"
                )
            else:
                self.get_logger().info(f'  Waypoint {i} OK')

            joints = [
                result['shoulder_rotation'],
                result['shoulder_pitch'],
                result['elbow'],
                result['wrist_pitch'],
                result['wrist_roll'],
                wp['gripper'],
            ]
            steps.append({'joints': joints, 'interval': wp['interval']})
            last_q = joints[:5]

        return steps

    def _step(self):
        self._timer.cancel()

        if self._index >= len(self._steps):
            self.get_logger().info('Tall tower complete.')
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
            f'Step {self._index}/{len(self._steps)}  '
            f'gripper={"OPEN" if step["joints"][5] > 0.5 else "CLOSED"}'
        )

        if self._index < len(self._steps):
            self._timer = self.create_timer(
                self._steps[self._index]['interval'], self._step
            )


def main(args=None):
    rclpy.init(args=args)
    node = PickAndPlace()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
