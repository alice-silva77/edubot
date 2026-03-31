import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from scipy.optimize import minimize
from python_controllers.inverse_kinematics import (
    inverse_kinematics, forward_kinematics, cost_function,
    rpy_to_matrix, rotation_error, BOUNDS,
)


# Gripper values 
GRIPPER_OPEN   = np.pi / 8   
GRIPPER_CLOSED = np.pi / 50        

# Object pick location: in front of the robot and to its right
PICK_X, PICK_Y, PICK_Z = 0.05, 0.15, 0.055

# Object place location: to the left of pick, same depth and height
PLACE_X, PLACE_Y, PLACE_Z = -0.05, 0.15, 0.055

# Safe transit height: raise to this Z before any lateral move
APPROACH_Z = 0.10

# Gripper orientation: pointing down 
GRASP_PITCH, GRASP_ROLL, GRASP_YAW = np.pi, 0.0, 0.0

# Seconds between each waypoint during transit
MOVE_INTERVAL  = 1.0
# Seconds to hold still at grasp / release (gives gripper time to actuate)
DWELL_INTERVAL = 3.0

# IK restarts
IK_RESTARTS = 12



JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]


def _wp(x, y, z, gripper, interval=MOVE_INTERVAL,
        pitch=GRASP_PITCH, roll=GRASP_ROLL, yaw=GRASP_YAW):
    return dict(x=x, y=y, z=z,
                pitch=pitch, roll=roll, yaw=yaw,
                gripper=gripper, interval=interval)


def _dwell(x, y, z, gripper,
           pitch=GRASP_PITCH, roll=GRASP_ROLL, yaw=GRASP_YAW):
    return _wp(x, y, z, gripper, interval=DWELL_INTERVAL,
               pitch=pitch, roll=roll, yaw=yaw)



#  Waypoint sequence

WAYPOINTS_SPEC = [
    # ── Approach pick ──────────────────────────────────────────
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),      # above pick, open
    _wp   (PICK_X,  PICK_Y,  PICK_Z,     GRIPPER_OPEN),      # lower to object
    _wp   (PICK_X,  PICK_Y,  PICK_Z,     GRIPPER_CLOSED),    # GRASP
    # ── Lift and transit to place ──────────────────────────────
    _dwell(PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED),    # lift
    _wp   (PLACE_X, PLACE_Y, APPROACH_Z,    GRIPPER_CLOSED), # transit
    _wp   (PLACE_X, PLACE_Y, PLACE_Z,    GRIPPER_CLOSED),    # lower to platform
    # ── Retreat and return to pick ─────────────────────────────
    _wp   (PLACE_X, PLACE_Y, PLACE_Z, GRIPPER_OPEN),         # RELEASE
    _dwell(PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),      # lift away
    _wp   (PLACE_X, PLACE_Y, PLACE_Z,    GRIPPER_OPEN),      # lower to re-grasp
    _wp   (PLACE_X, PLACE_Y, PLACE_Z,    GRIPPER_CLOSED),    # GRASP 
    # ── Lift and transit back to original pick location ────────
    _dwell(PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED),    # lift
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED),    # transit
    _wp   (PICK_X,  PICK_Y,  PICK_Z,     GRIPPER_CLOSED),    # lower to platform
    # ── Retreat to safe height ─────────────────────────────────
    _wp   (PICK_X,  PICK_Y,  PLACE_Z, GRIPPER_OPEN),         # RELEASE
    _dwell(PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),   # lift away - done
]



class PickAndPlace(Node):
    def __init__(self):
        super().__init__('pick_and_place')

        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all waypoints...')
        self._steps = self._compute_all_ik(WAYPOINTS_SPEC)

        if not self._steps:
            self.get_logger().error('No valid IK solutions — check positions/orientation.')
            return

        self.get_logger().info(
            f'IK ready: {len(self._steps)} steps. Starting pick-and-place.'
        )

        self._index = 0
        # First interval from the first waypoint spec
        self._timer = self.create_timer(
            WAYPOINTS_SPEC[0]['interval'], self._step
        )

    # ----------------------------------------------------------

    def _compute_all_ik(self, specs):
        steps = []
        last_q = [0.0] * 5

        for i, wp in enumerate(specs):
            result = inverse_kinematics(
                wp['x'], wp['y'], wp['z'],
                wp['roll'], wp['pitch'], wp['yaw'],
                q0=last_q,
                n_restarts=IK_RESTARTS,
            )
            if not result['success']:
                self.get_logger().warn(
                    f"IK failed for waypoint {i} "
                    f"({wp['x']:.3f}, {wp['y']:.3f}, {wp['z']:.3f}): "
                    f"{result['message']}"
                )
                # Still use best-effort result so motion continues
            else:
                self.get_logger().info(f'  Waypoint {i} OK')
                self.get_logger().info(f"    Joint values: {result['shoulder_rotation']:.4f}, {result['shoulder_pitch']:.4f}, {result['elbow']:.4f}, {result['wrist_roll']:.4f}")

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
            self.get_logger().info('Pick-and-place complete.')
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

        # Schedule next step with that step's interval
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