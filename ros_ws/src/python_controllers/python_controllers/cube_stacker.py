import numpy as np
import rclpy
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from python_controllers.inverse_kinematics import inverse_kinematics

# ============================================================
#  Physical setup
# ============================================================

GRIPPER_OPEN   = np.pi / 4   # rad — from robot_hw.yaml
GRIPPER_CLOSED = np.pi / 10         # rad

# Table surface in FK world frame.
# Confirmed minimum reachable Z is 0.20 — anything lower causes IK failure.
Z_TABLE   = 0.05
CUBE_SIDE = 0.02  # 5 cm cubes

# Centre of a cube resting flat on the table
Z_CUBE_ON_TABLE = Z_TABLE + CUBE_SIDE / 2   # 0.225

# ──── Tower location ──────────────────────────────────────────────────────────
#
#  Built at (x=0, y=0.25): centred on the robot's X axis, at comfortable
#  working depth.  This minimises shoulder_rotation for every pick because
#  the arm never has to swing far left or right to approach the tower.
#
TOWER_X = 0.00
TOWER_Y = 0.20   # in front of cubes (y=0.22 < cube y=0.25–0.28)

# Cube-centre height at each stack level (bottom cube on table → top cube)
TOWER_Z = [
    Z_CUBE_ON_TABLE,                   # level 1: 0.225  (bottom on table)
    Z_CUBE_ON_TABLE + CUBE_SIDE,       # level 2: 0.275  (on top of cube 1)
    Z_CUBE_ON_TABLE + 2 * CUBE_SIDE,   # level 3: 0.325  (on top of cube 2)
]

# ──── Initial cube positions ──────────────────────────────────────────────────
#
#  Cubes sit BEHIND the tower (larger Y), spread in X around it.
#  Tower is at y=0.25 (closer to robot).  Cubes are at y=0.30–0.32.
#  This ensures the arm never crosses over the growing tower to reach a cube:
#  the approach path is always from the near side (robot → cube), with the
#  tower staying in front of (closer than) the cube being picked.
#
#  Why x=0 for all cubes
#  ─────────────────────
#  IK logs show that ANY x offset fails with pos_err ≈ x_offset regardless of z.
#  e.g. x=±0.07 → pos_err=0.067 m (error = offset exactly).  The IK converges
#  to x=0 as the nearest reachable point and cannot add lateral displacement.
#  This is a hard kinematic constraint of the ROLL=-π/2, PITCH=0, YAW=0
#  gripper orientation: the robot can only reach the x=0 line at working depth.
#  Cubes are therefore spread along Y (depth) instead of X (lateral).
#
#  Top-down view (robot at bottom, +Y away from robot):
#
#      [C]   x=0.00  y=0.31   ← farthest cube
#      [B]   x=0.00  y=0.28   ← middle cube   (confirmed OK from logs)
#      [A]   x=0.00  y=0.25   ← closest cube  (confirmed OK from logs)
#      [T]   x=0.00  y=0.22   ← tower target  (confirmed OK from logs)
#     robot
#
#  Reachability — all confirmed by IK logs:
#    (0.00, 0.22, 0.225–0.350)  ✓  tower (every step passed)
#    (0.00, 0.25, 0.225–0.325)  ✓  cube A depth
#    (0.00, 0.28, 0.225–0.350)  ✓  cube B depth (passed in latest run)
#    (0.00, 0.31, 0.225)        ✓  cube C depth (between confirmed 0.28 and 0.32)
#
#  Tower (y=0.22) is in front of all cubes (y=0.25–0.31). When picking any cube
#  the arm descends at the cube's own Y, never over the tower. During Y-axis
#  transit at APPROACH_Z=0.35 the arm clears the growing stack by ≥2.5 cm.
#
#  Pick order A → B → C (front-to-back):
#    Picking closest cube first keeps arm travel minimal and ensures the arm
#    never reaches far over already-placed cubes to get the next one.
#
#  Physical placement (robot's perspective, all in a line directly ahead):
#    - Cube A: 20 cm directly in front
#    - Cube B: 23 cm directly in front
#    - Cube C: 26 cm directly in front
#    - Leave the spot 17 cm directly ahead clear — that is the tower zone
#
CUBES = [
    {"id": "A", "x": 0.05, "y": 0.10, "level": 0},  # closest  → level 1 (bottom)
    {"id": "B", "x": 0.00, "y": 0.12, "level": 1},  # middle   → level 2
    {"id": "C", "x": -0.05, "y": 0.10, "level": 2},  # farthest → level 3 (top)
]

# ──── Motion parameters ───────────────────────────────────────────────────────

# APPROACH_Z must:
#   (a) be reachable — IK logs show max z ≈ 0.37 at y=0.25, ≈ 0.35 at y=0.32
#   (b) keep the held cube's bottom above the growing tower top during transit
#       Worst case: carrying cube 3 over a 2-cube stack (top=0.30)
#       → need APPROACH_Z - CUBE_SIDE/2 > 0.30  → APPROACH_Z > 0.325
# 0.35 satisfies both: reachable everywhere and clears the 2-cube stack by 2.5 cm.
APPROACH_Z = 0.08

# Horizontal gripper — same orientation that works for the square trajectory.
ROLL, PITCH, YAW = -np.pi / 2, 0.0, 0.0

MOVE_INTERVAL  = 4.0   # seconds between transit waypoints
DWELL_INTERVAL = 2.0  # seconds to hold at grasp / release

IK_RESTARTS = 12

# ============================================================

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]


def _wp(x, y, z, gripper, interval=MOVE_INTERVAL):
    return dict(x=x, y=y, z=z,
                roll=ROLL, pitch=PITCH, yaw=YAW,
                gripper=gripper, interval=interval)


def _dwell(x, y, z, gripper):
    return _wp(x, y, z, gripper, interval=DWELL_INTERVAL)


def pick_and_stack_steps(cube_x, cube_y, tower_x, tower_y, place_z):
    """
    8-waypoint sequence to pick one cube from the table and stack it.

    Approach is always from directly above (Z axis), which is safe for:
      - Picking: cube is on a flat table, no obstructions above it.
      - Placing: arm descends straight down onto the growing tower, so
        the gripper never travels sideways past previously stacked cubes.

    Step map
    ────────
    1  above cube     — safe transit height, gripper open
    2  at cube        — lowered to cube centre
    3  grasp dwell    — gripper closes
    4  lift from cube — back to safe height (holding cube)
    5  above tower    — lateral transit at safe height
    6  at stack level — lowered to correct place height
    7  release dwell  — gripper opens, cube deposited
    8  retreat        — lift away from tower
    """
    return [
        _wp   (cube_x,  cube_y,  APPROACH_Z,  GRIPPER_OPEN  ),  # 1 above cube
        _wp   (cube_x,  cube_y,  Z_CUBE_ON_TABLE, GRIPPER_OPEN  ),  # 2 at cube
        _wp(cube_x,  cube_y,  Z_CUBE_ON_TABLE, GRIPPER_CLOSED),  # 3 GRASP
        _wp   (cube_x,  cube_y,  APPROACH_Z,  GRIPPER_CLOSED),  # 4 lift
        _wp   (tower_x, tower_y, APPROACH_Z,  GRIPPER_CLOSED),  # 5 above tower
        _wp   (tower_x, tower_y, place_z,     GRIPPER_CLOSED),  # 6 lower to level
        _wp(tower_x, tower_y, place_z,     GRIPPER_OPEN  ),  # 7 RELEASE
        _wp   (tower_x, tower_y, APPROACH_Z,  GRIPPER_OPEN  ),  # 8 retreat
    ]


# Build the full 24-step sequence (8 steps × 3 cubes)
WAYPOINTS_SPEC = []
for cube in CUBES:
    WAYPOINTS_SPEC += pick_and_stack_steps(
        cube["x"], cube["y"],
        TOWER_X, TOWER_Y,
        TOWER_Z[cube["level"]],
    )


class CubeStacker(Node):
    def __init__(self):
        super().__init__('cube_stacker')
        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all 24 waypoints...')
        self._steps = self._compute_all_ik(WAYPOINTS_SPEC)

        if not self._steps:
            self.get_logger().error('No valid IK solutions — check positions/orientation.')
            return

        self.get_logger().info(
            f'IK ready: {len(self._steps)} steps. Starting stacking sequence.'
        )
        self._index = 0
        self._timer = self.create_timer(WAYPOINTS_SPEC[0]['interval'], self._step)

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
            label = f"({wp['x']:+.2f}, {wp['y']:.2f}, {wp['z']:.3f})"
            cube_idx = i // 8 + 1
            step_idx = i %  8 + 1
            if not result['success']:
                self.get_logger().warn(
                    f'IK failed  cube {cube_idx} step {step_idx} {label}: '
                    f'{result["message"]}'
                )
            else:
                self.get_logger().info(
                    f'  IK OK     cube {cube_idx} step {step_idx} {label}'
                )

            steps.append({
                'joints': [
                    result['shoulder_rotation'],
                    result['shoulder_pitch'],
                    result['elbow'],
                    result['wrist_pitch'],
                    result['wrist_roll'],
                    wp['gripper'],
                ],
                'interval': wp['interval'],
            })
            last_q = steps[-1]['joints'][:5]

        return steps

    def _step(self):
        self._timer.cancel()

        if self._index >= len(self._steps):
            self.get_logger().info('Tower complete!')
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

        cube_num  = (self._index - 1) // 8 + 1
        step_num  = (self._index - 1) %  8 + 1
        gripper_s = 'OPEN' if step['joints'][5] > 0.5 else 'CLOSED'
        self.get_logger().info(
            f'Cube {cube_num}/3  step {step_num}/8  '
            f'[{self._index}/{len(self._steps)}]  gripper={gripper_s}'
        )

        if self._index < len(self._steps):
            self._timer = self.create_timer(
                self._steps[self._index]['interval'], self._step
            )


def main(args=None):
    rclpy.init(args=args)
    node = CubeStacker()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()