import numpy as np
from scipy.optimize import minimize
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from python_controllers.inverse_kinematics import (
    inverse_kinematics,
    forward_kinematics, cost_function, rpy_to_matrix, rotation_error, BOUNDS,
)

# Feasible poses to be explored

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

# Experimentally defined seeds to explore elbow-up and elbow-down configurations for each pose

POSE_SEEDS = [
    # Pose 1
    [[-0.227,  0.570, -0.782,  0.355, -0.002],
     [-0.217,  0.520, -0.523, -0.385,  0.009]],
    # Pose 2
    [[-1.303, -0.182,  0.447,  1.306, -0.267],
     [-1.256, -0.905,  1.779,  1.439,  0.015]],
    # Pose 3
    [[-0.005,  0.580, -0.026,  1.595,  1.592],
     [ 0.099, -0.528,  1.769,  1.167,  1.603]],
    # Pose 4
    [[ 0.040,  0.410,  0.529,  1.118,  1.592],
     [ 0.046, -0.276,  1.784,  0.701,  1.591]],
]

# Time in each pose
DWELL_TIME         = 8.0   

# Minimum difference in shoulder/elbow angles to consider two configurations distinct
DISTINCT_THRESHOLD = 0.3   

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]



def _ik_from_seed(x, y, z, roll, pitch, yaw, q0, tol=1e-7):
    """Run IK from a single initial configuration — no random restarts."""
    target_pos = np.array([x, y, z])
    target_R   = rpy_to_matrix(roll, pitch, yaw)

    res = minimize(
        cost_function,
        np.array(q0, dtype=float),
        args=(target_pos, target_R, 1.0, 1.0),
        method='L-BFGS-B',
        bounds=BOUNDS,
        options={'maxiter': 10_000, 'ftol': tol, 'gtol': tol},
    )

    q       = res.x
    T_sol   = forward_kinematics(*q)
    pos_err = float(np.linalg.norm(T_sol[:3, 3] - target_pos))
    rot_err = float(np.linalg.norm(rotation_error(T_sol[:3, :3], target_R)))
    success = (pos_err < 1e-2) and (rot_err < 1e-1)

    return {
        'success':           success,
        'shoulder_rotation': float(q[0]),
        'shoulder_pitch':    float(q[1]),
        'elbow':             float(q[2]),
        'wrist_pitch':       float(q[3]),
        'wrist_roll':        float(q[4]),
        'position_error':    pos_err,
        'orientation_error': rot_err,
    }


def _arm_config(r):
    """The 3 joints that define elbow configuration (wrist joints are excluded)."""
    return [r['shoulder_rotation'], r['shoulder_pitch'], r['elbow']]


def _is_distinct(arm_new, kept_arms):
    for arm in kept_arms:
        if max(abs(a - b) for a, b in zip(arm_new, arm)) < DISTINCT_THRESHOLD:
            return False
    return True



class ElbowConfigs(Node):
    def __init__(self):
        super().__init__('elbow_configs')

        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all 4 poses...')
        self._steps = self._compute_all_ik()

        if not self._steps:
            self.get_logger().error('No IK solutions found — nothing to execute.')
            return

        self.get_logger().info(
            f'IK ready. Will visit {len(self._steps)} configurations, '
            f'{DWELL_TIME:.1f} s each.'
        )
        self._index = 0
        self._timer = self.create_timer(0.5, self._step)

    def _compute_all_ik(self):
        steps = []

        for pose, seeds in zip(POSES, POSE_SEEDS):
            px, py, pz = pose['x'], pose['y'], pose['z']
            pr, pp, pw = pose['roll'], pose['pitch'], pose['yaw']

            distinct  = []
            kept_arms = []

            for i, seed in enumerate(seeds):
                result = _ik_from_seed(px, py, pz, pr, pp, pw, seed)

            
                if not result['success'] and abs(seed[0]) > 0.1:
                    seed_flipped = [-seed[0]] + seed[1:]
                    result_flipped = _ik_from_seed(px, py, pz, pr, pp, pw, seed_flipped)
                    if result_flipped['success']:
                        result = result_flipped

                if not result['success']:
                    self.get_logger().warn(
                        f"  [{pose['label']} / seed {i+1}] IK did not converge — "
                        f"pos_err={result['position_error']*1000:.1f} mm  "
                        f"rot_err={result['orientation_error']:.4f} rad  "
                        f"skipping this configuration."
                    )
                    continue

                self.get_logger().info(
                    f"  [{pose['label']} / seed {i+1}] IK OK — "
                    f"shoulder_pitch={result['shoulder_pitch']:+.3f}  "
                    f"elbow={result['elbow']:+.3f}  "
                    f"pos_err={result['position_error']*1000:.2f} mm  "
                    f"rot_err={result['orientation_error']:.4f} rad"
                )

                arm = _arm_config(result)
                if _is_distinct(arm, kept_arms):
                    distinct.append(result)
                    kept_arms.append(arm)
                else:
                    self.get_logger().warn(
                        f"  [{pose['label']} / seed {i+1}] converged to same arm "
                        f"configuration as seed 1 — skipping duplicate."
                    )

            self.get_logger().info(
                f"  [{pose['label']}] → {len(distinct)} distinct configuration(s)."
            )

            for i, result in enumerate(distinct):
                config_name = (
                    f"elbow_{'positive' if result['elbow'] >= 0 else 'negative'}"
                )
                joints = [
                    result['shoulder_rotation'],
                    result['shoulder_pitch'],
                    result['elbow'],
                    result['wrist_pitch'],
                    result['wrist_roll'],
                    pose['gripper'],
                ]
                steps.append({
                    'joints':    joints,
                    'label':     f"{pose['label']} / {config_name}",
                    'elbow_val': result['elbow'],
                })

        return steps

    def _step(self):
        self._timer.cancel()

        if self._index >= len(self._steps):
            self.get_logger().info('All elbow configurations visited.')
            return

        step = self._steps[self._index]
        self._index += 1

        msg = JointTrajectory()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.joint_names  = JOINT_NAMES

        point = JointTrajectoryPoint()
        point.positions  = step['joints']
        point.velocities = [0.0] * 6
        msg.points = [point]

        self._pub.publish(msg)
        self.get_logger().info(
            f"Moving to {step['label']}  "
            f"({self._index}/{len(self._steps)})  —  "
            f"elbow={step['elbow_val']:+.3f} rad  "
            f"joints: [{', '.join(f'{v:.3f}' for v in step['joints'][:5])}]"
        )

        if self._index < len(self._steps):
            self._timer = self.create_timer(DWELL_TIME, self._step)


def main(args=None):
    rclpy.init(args=args)
    node = ElbowConfigs()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()