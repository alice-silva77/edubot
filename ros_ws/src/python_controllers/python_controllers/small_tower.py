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
GRIPPER_OPEN   = np.pi / 6  
GRIPPER_CLOSED = np.pi / 13       


PICK_X, PICK_Y, PICK_Z = 0.00, 0.18, 0.04

PLACE_X, PLACE_Y, PLACE_Z = 0.10, 0.14, 0.0403

HOR_STEP = 0.02
VER_STEP = 0.0207

APPROACH_Z = 0.20

GRASP_ROLL, GRASP_PITCH, GRASP_YAW = np.pi, 0.0, 0.0

# Seconds between each waypoint during transit
MOVE_INTERVAL  = 1.8
# Seconds to hold still at grasp / release (gives gripper time to actuate)
DWELL_INTERVAL = 2.0

# IK restarts 
IK_RESTARTS = 12

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]


def _wp(x, y, z, gripper, interval=MOVE_INTERVAL,
        roll=GRASP_ROLL, pitch=GRASP_PITCH, yaw=GRASP_YAW):
    """Helper: bundle a Cartesian waypoint."""
    return dict(x=x, y=y, z=z,
                roll=roll, pitch=pitch, yaw=yaw,
                gripper=gripper, interval=interval)


def _dwell(x, y, z, gripper,
           roll=GRASP_ROLL, pitch=GRASP_PITCH, yaw=GRASP_YAW):
    """Same position, longer hold — used during grasp / release."""
    return _wp(x, y, z, gripper, interval=DWELL_INTERVAL,
               roll=roll, pitch=pitch, yaw=yaw)



WAYPOINTS_SPEC = [
    # ── Approach pick ──────────────────────────────────────────
    _wp   (PICK_X + 0.1,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),   # above pick, open
    _wp   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP*3,     GRIPPER_OPEN),   # lower to object
    _dwell   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP*3,     GRIPPER_CLOSED), # GRASP
    # ── Lift and transit to place ──────────────────────────────
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED), # lift
    _dwell   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED), # transit
    _wp   (PLACE_X, PLACE_Y, PLACE_Z,    GRIPPER_CLOSED),   # RELEASE
    # ── Retreat and return to pick ─────────────────────────────
    _dwell   (PLACE_X, PLACE_Y, PLACE_Z, GRIPPER_OPEN),   # lift away
    _wp   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),   # lift away
    # ── Approach pick ──────────────────────────────────────────
    _dwell   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),   # above pick, open
    _wp   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP*2,     GRIPPER_OPEN),   # lower to object
    _dwell   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP*2 - 0.002,     GRIPPER_CLOSED), # GRASP
    # ── Lift and transit to place ──────────────────────────────
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED), # lift
    _dwell   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED), # transit
    _wp   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP,    GRIPPER_CLOSED),   # RELEASE
    # ── Retreat and return to pick ─────────────────────────────
    _wp   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP, GRIPPER_OPEN),   # lift away
    _wp   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),   # lift away
    # ── Approach pick ──────────────────────────────────────────
    _dwell   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),   # above pick, open
    _wp   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP,     GRIPPER_OPEN),   # lower to object
    _dwell   (PICK_X,  PICK_Y,  PICK_Z + VER_STEP - 0.002,     GRIPPER_CLOSED), # GRASP
    # ── Lift and transit to place ──────────────────────────────
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED), # lift
    _dwell   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED), # transit
    _wp   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP*2,    GRIPPER_CLOSED),   # RELEASE
    # ── Retreat and return to pick ─────────────────────────────
    _dwell   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP*2, GRIPPER_OPEN),   # lift away
    _wp   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),   # lift away
    # ── Approach pick ──────────────────────────────────────────
    _dwell   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_OPEN),   # above pick, open
    _wp   (PICK_X,  PICK_Y + 0.001,  PICK_Z,     GRIPPER_OPEN),   # lower to object
    _dwell   (PICK_X,  PICK_Y + 0.001,  PICK_Z,     GRIPPER_CLOSED), # GRASP
    # ── Lift and transit to place ──────────────────────────────
    _wp   (PICK_X,  PICK_Y,  APPROACH_Z, GRIPPER_CLOSED), # lift
    _dwell   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_CLOSED), # transit
    _wp   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP*3,    GRIPPER_CLOSED),   # RELEASE
    # ── Retreat and return to pick ─────────────────────────────
    _dwell   (PLACE_X, PLACE_Y, PLACE_Z + VER_STEP*3, GRIPPER_OPEN),   # lift away
    _wp   (PLACE_X, PLACE_Y, APPROACH_Z, GRIPPER_OPEN),   # lift away

]


def _ik_wrist_fixed(x, y, z, roll, pitch, yaw, wrist_pitch, q0=None, n_restarts=IK_RESTARTS):

    target_pos = np.array([x, y, z])
    target_R   = rpy_to_matrix(roll, pitch, yaw)

    # Bounds for the 4 free joints: sr, sp, el, wr  (wrist_pitch excluded)
    bounds_4 = [BOUNDS[0], BOUNDS[1], BOUNDS[2], BOUNDS[4]]

    def cost(q4):
        q = [q4[0], q4[1], q4[2], wrist_pitch, q4[3]]
        return cost_function(q, target_pos, target_R)

    rng = np.random.default_rng(42)
    seeds = []
    if q0 is not None:
        seeds.append([q0[0], q0[1], q0[2], q0[4]])  # skip q0[3] (wrist_pitch)
    while len(seeds) < n_restarts:
        seeds.append([rng.uniform(lo, hi) for lo, hi in bounds_4])

    best, best_cost = None, np.inf
    for seed in seeds:
        res = minimize(cost, seed, method='L-BFGS-B', bounds=bounds_4,
                       options={'maxiter': 10_000, 'ftol': 1e-7, 'gtol': 1e-7})
        if res.fun < best_cost:
            best_cost, best = res.fun, res

    q_sol = [best.x[0], best.x[1], best.x[2], wrist_pitch, best.x[3]]
    T_sol = forward_kinematics(*q_sol)
    pos_err = float(np.linalg.norm(T_sol[:3, 3] - target_pos))
    rot_err = float(np.linalg.norm(rotation_error(T_sol[:3, :3], target_R)))
    success = pos_err < 1e-1 and rot_err < 1e-1
    return {
        'success':           success,
        'shoulder_rotation': q_sol[0],
        'shoulder_pitch':    q_sol[1],
        'elbow':             q_sol[2],
        'wrist_pitch':       wrist_pitch,
        'wrist_roll':        q_sol[3],
        'message': f'joint values ={q_sol[0]:.4f}, {q_sol[1]:.4f}, {q_sol[2]:.4f}, {q_sol[3]:.4f}' if success else
                   f'pos_err={pos_err:.4f} m, rot_err={rot_err:.4f} rad',
    }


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