import rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# Add paths to imports if running standalone
import sys
import os
_install_dir = os.environ.get('AMENT_PREFIX_PATH', '').split(':')[0] if 'AMENT_PREFIX_PATH' in os.environ else None
if _install_dir and _install_dir not in sys.path:
    sys.path.insert(0, _install_dir)

# Resolved-rate control: maps desired end-effector velocity to joint velocities via Jacobian
from python_controllers.jacobian import build_numeric_functions
from rclpy.qos import QoSProfile, ReliabilityPolicy

qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

# Control parameters
V_DESIRED  = np.array([0.1, 0.0, 0.0])   # target velocity: 0.1 m/s along X
DURATION   = 2                           # run for 2 seconds
TIMER_PERIOD = 0.04                      # 25 Hz control loop
N_JOINTS   = 5                           # arm joints (gripper separate)


class JacobianVelocityControl(Node):
    """ROS 2 node implementing velocity control.
    
    Computes joint velocities from desired end-effector velocity using the
    linear Jacobian pseudoinverse: theta_dot = J_lin^+ * v_desired
    """

    def __init__(self, fk, J_lin):
        super().__init__('jacobian_velocity_control')

        self._fk    = fk       # numeric forward kinematics function
        self._J_lin = J_lin    # numeric linear Jacobian function

        self._theta         = None   # current joint angles (from /joint_states)
        self._theta_initial = None   # starting configuration for error analysis
        self._done = False
        self._t_elapsed = 0.0
        self._running   = False      # starts once first joint state arrives

        # Subscriber: reads current joint angles
        self._sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos
        )

        # Publisher: sends joint velocity commands 
        self._pub = self.create_publisher(
            JointTrajectory,
            'joint_cmds',
            10
        )

        self._timer = self.create_timer(TIMER_PERIOD, self._timer_callback)

        self.get_logger().info(
            f'\n{"="*55}\n'
            f'  Jacobian velocity control node started\n'
            f'  Desired velocity : {V_DESIRED} m/s\n'
            f'  Duration         : {DURATION} s\n'
            f'  Waiting for joint states...\n'
            f'{"="*55}'
        )


    def _joint_state_callback(self, msg):
        """Store current joint angles. Record initial pose on first message."""
        if len(msg.position) < N_JOINTS:
            return

        self._theta = np.array(msg.position[:N_JOINTS], dtype=float)

        # On first message, record starting configuration
        if self._theta_initial is None:
            self._theta_initial = self._theta.copy()
            pos_start = self._fk(self._theta_initial)[:3]
            self.get_logger().info(
                f'Initial joint angles (rad): {np.round(self._theta_initial, 4).tolist()}\n'
                f'Initial end-effector pos  : {np.round(pos_start, 4).tolist()}'
            )
            self._running = True


    def _timer_callback(self):
        """Execute one step of resolved-rate control at 25 Hz.
        
        Pseudoinverse maps desired Cartesian velocity to joint velocities
        """
        msg   = JointTrajectory()
        point = JointTrajectoryPoint()

        # Wait until we have received at least one joint state
        if not self._running or self._theta is None:
            point.velocities = [0.0] * (N_JOINTS + 1)   # +1 for gripper
            msg.points = [point]
            self._pub.publish(msg)
            return

        if self._t_elapsed < DURATION:
            # Resolved-rate control: J_lin^+ maps v → theta_dot
            Jl = self._J_lin(self._theta)           # current Jacobian [3×5]
            Jl_pinv = np.linalg.pinv(Jl)            # pseudoinverse [5×3]
            theta_dot = Jl_pinv @ V_DESIRED         # joint velocity command

            self._t_elapsed += TIMER_PERIOD

            # Log progress every 0.5 seconds
            if abs(self._t_elapsed % 0.5) < TIMER_PERIOD:
                pos_now = self._fk(self._theta)[:3]
                self.get_logger().info(
                    f't={self._t_elapsed:.1f}s | '
                    f'pos={np.round(pos_now, 4).tolist()} | '
                    f'theta_dot={np.round(theta_dot, 4).tolist()}'
                )

            point.velocities = theta_dot.tolist() + [0.0]   # gripper stays still

        else:
            # Duration reached; stop motion and report results
            point.velocities = [0.0] * (N_JOINTS + 1)
            if not self._done:
                self._report_final()
                self._done = True

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.points = [point]
        self._pub.publish(msg)


    def _report_final(self):
        """Compare actual end-effector path to ideal straight line trajectory."""
        pos_start = self._fk(self._theta_initial)[:3]
        pos_final = self._fk(self._theta)[:3]

        actual_displacement    = pos_final - pos_start
        predicted_displacement = V_DESIRED * DURATION       # ideal straight line
        error                  = np.linalg.norm(actual_displacement - predicted_displacement)

        self.get_logger().info(
            f'\n{"="*55}\n'
            f'  Test complete\n'
            f'{"="*55}\n'
            f'  Start position          : {np.round(pos_start, 4).tolist()}\n'
            f'  End position            : {np.round(pos_final, 4).tolist()}\n'
            f'\n'
            f'  Actual displacement     : {np.round(actual_displacement,    4).tolist()}\n'
            f'  Predicted displacement  : {np.round(predicted_displacement, 4).tolist()}\n'
            f'    (= v_desired * duration, ideal straight line)\n'
            f'\n'
            f'  Error                   : {error*100:.3f} cm\n'
        )



def main(args=None):
    """Build symbolic Jacobian, then start the control node."""
    rclpy.init(args=args)

    print("Building FK and Jacobian functions...")
    fk, J_lin, _ = build_numeric_functions()
    print("Ready. Starting control node.\n")

    node = JacobianVelocityControl(fk, J_lin)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()