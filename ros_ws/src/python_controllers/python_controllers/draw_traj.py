import numpy as np
import rclpy
import os
import json
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from python_controllers.inverse_kinematics import (
    inverse_kinematics, BOUNDS,
)

# Solves IK for waypoints and executes trajectory on real or sim robot

# Drawing parameters
CENTRE_X = 0.13
CENTRE_Y = 0.15

SCALE = 0.02   # letter height = 2*SCALE

DRAW_Z    = 0.08   # height where pen touches paper
TRANSIT_Z = 0.100  # height when moving between letters

DRAW_PITCH, DRAW_ROLL, DRAW_YAW = np.pi, 0.0, 0.0

MOVE_INTERVAL  = 2.0   # time for transit moves
DWELL_INTERVAL = 0.5   # time at drawing points

IK_RESTARTS   = 20
IK_CACHE_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'ik_cache_square.json')

# Cache stores solved IK for fast reuse on subsequent runs
# Delete cache if you change letter geometry, drawing params, or IK settings:
#   rm ik_cache_square.json

JOINT_NAMES = [
    'shoulder_rotation', 'shoulder_pitch', 'elbow',
    'wrist_pitch', 'wrist_roll', 'gripper',
]

GRIPPER_HOLD = -0.03


# Waypoint helpers: build trajectory points with standard orientation

def _wp(x, y, z, interval=MOVE_INTERVAL,
        pitch=DRAW_PITCH, roll=DRAW_ROLL, yaw=DRAW_YAW):
    """Create waypoint dict"""
    return dict(x=x, y=y, z=z,
                roll=roll, pitch=pitch, yaw=yaw,
                interval=interval)


def _draw(points, z=DRAW_Z):
    """Convert 2D points to waypoints at drawing height"""
    return [_wp(x, y, z) for x, y in points]


def _move_to(x, y):
    """Move to (x,y): rise to transit height, then lower to drawing height"""
    return [
        _wp(x, y, TRANSIT_Z),
        _wp(x, y, DRAW_Z, DWELL_INTERVAL),
    ]


# Letter geometry: D, A, B defined by stroke segments 
# Coordinates are in robot frame [m] relative to workspace origin

def letter_D(cx, cy, s):
    """D: vertical spine + curved right side"""
    spine = [
        (cx - 0.5*s, cy - s),
        (cx - 0.5*s, cy + s),
    ]
    arc = []
    for t in np.linspace(0, 1, 12):
        angle = np.pi/2 - np.pi * t
        ax = cx - 0.5*s + 1.2*s * np.cos(angle)
        ay = cy + s * np.sin(angle)
        arc.append((ax, ay))
    return spine, arc


def letter_A(cx, cy, s):
    """A: two diagonal strokes + horizontal crossbar"""
    left = [
        (cx - 0.6*s, cy - s),
        (cx,          cy + s),
    ]
    right = [
        (cx,          cy + s),
        (cx + 0.6*s, cy - s),
    ]
    crossbar = [
        (cx - 0.3*s, cy),
        (cx + 0.3*s, cy),
    ]
    return left, right, crossbar


def letter_B(cx, cy, s):
    """B: spine + top arc + bottom arc"""
    spine = [
        (cx - 0.5*s, cy - s),
        (cx - 0.5*s, cy + s),
    ]
    top_arc = []
    for t in np.linspace(0, 1, 8):
        angle = np.pi/2 - np.pi * t
        ax = cx - 0.5*s + 0.8*s * np.cos(angle)
        ay = cy + 0.5*s + 0.5*s * np.sin(angle)
        top_arc.append((ax, ay))
    bottom_arc = []
    for t in np.linspace(0, 1, 8):
        angle = np.pi/2 - np.pi * t
        ax = cx - 0.5*s + 0.9*s * np.cos(angle)
        ay = cy - 0.5*s + 0.5*s * np.sin(angle)
        bottom_arc.append((ax, ay))
    return spine, top_arc, bottom_arc


# Position each letter: D on left, A center, B on right
# Build full sequence with transit moves connecting letters

D_cx = CENTRE_X - 2.5 * SCALE
A_cx = CENTRE_X
B_cx = CENTRE_X + 2.5 * SCALE
cy   = CENTRE_Y

D_spine, D_arc             = letter_D(D_cx, cy, SCALE)
A_left, A_right, A_cross   = letter_A(A_cx, cy, SCALE)
B_spine, B_top, B_bot      = letter_B(B_cx, cy, SCALE)

# Combine all strokes with transit moves between letters
WAYPOINTS_SPEC = (
    # ── Draw D 
    _move_to(*D_spine[0])
    + _draw(D_spine)
    + _draw(D_arc)
    + [_wp(*D_arc[-1], TRANSIT_Z)]

    # ── Draw A 
    + _move_to(*A_left[0])
    + _draw(A_left)                 
    + _draw(A_right)               
    + [_wp(*A_right[-1], TRANSIT_Z)]
    + _move_to(*A_cross[0])         
    + _draw(A_cross)
    + [_wp(*A_cross[-1], TRANSIT_Z)]

    # ── Draw B 
    + _move_to(*B_spine[0])
    + _draw(B_spine)                
    + _draw(B_top)                  
    + [_wp(*B_top[-1], TRANSIT_Z)]
    + _move_to(*B_spine[0])          
    + _draw(B_bot)                   
    + [_wp(*B_bot[-1], TRANSIT_Z)]

    # ── Return home
    + [_wp(0.0, 0.0, TRANSIT_Z)]
)


class DrawSquare(Node):
    """ROS 2 node that solves IK for all drawing waypoints and executes them sequentially"""
    
    def __init__(self):
        super().__init__('draw_square')

        self._pub = self.create_publisher(JointTrajectory, 'joint_cmds', 10)

        self.get_logger().info('Computing IK for all waypoints...')
        self._steps = self._compute_all_ik(WAYPOINTS_SPEC)

        if not self._steps:
            self.get_logger().error('No valid IK solutions — check positions.')
            return

        self.get_logger().info(
            f'IK ready: {len(self._steps)} steps. Starting draw.'
        )
        self._index = 0
        self._timer = self.create_timer(
            WAYPOINTS_SPEC[0]['interval'], self._step
        )

    def _compute_all_ik(self, specs):
        """Solve IK for all waypoints. Use cache if available."""
        if os.path.exists(IK_CACHE_FILE):
            with open(IK_CACHE_FILE) as f:
                cached = json.load(f)
            if len(cached) == len(specs):
                self.get_logger().info('IK loaded from cache.')
                return [{'joints': s['joints'], 'interval': s['interval']}
                        for s in cached]

        steps = []
        last_q = [0.0] * 5

        for i, wp in enumerate(specs):
            # Solve IK for each waypoint, seeding from previous solution
            result = inverse_kinematics(
                wp['x'], wp['y'], wp['z'],
                wp['roll'], wp['pitch'], wp['yaw'],
                q0=last_q,
                n_restarts=IK_RESTARTS,
            )
            joints = [
                result['shoulder_rotation'],
                result['shoulder_pitch'],
                result['elbow'],
                result['wrist_pitch'],
                result['wrist_roll'],
                GRIPPER_HOLD,
            ]
            if not result['success']:
                self.get_logger().warn(
                    f"IK failed waypoint {i}: {result['message']}"
                )
            else:
                self.get_logger().info(f'  Waypoint {i} OK')

            steps.append({'joints': joints, 'interval': wp['interval']})
            last_q = joints[:5]  # use this configuration to seed next IK

        # Cache solutions so future runs don't recompute
        with open(IK_CACHE_FILE, 'w') as f:
            json.dump(steps, f)
        self.get_logger().info(f'IK cached to {IK_CACHE_FILE}')

        return steps

    def _step(self):
        """Publish next joint configuration and schedule next step"""
        self._timer.cancel()

        if self._index >= len(self._steps):
            self.get_logger().info('Drawing complete.')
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
            f'Step {self._index}/{len(self._steps)}'
        )

        # Schedule next step using waypoint's interval (dwell or transit time)
        if self._index < len(self._steps):
            self._timer = self.create_timer(
                self._steps[self._index]['interval'], self._step
            )


def main(args=None):
    """Initialize ROS 2 and run the drawing node"""
    rclpy.init(args=args)
    node = DrawSquare()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()