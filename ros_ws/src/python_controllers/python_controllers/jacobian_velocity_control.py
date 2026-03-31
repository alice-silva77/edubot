import rclpy
import numpy as np
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

# ============================================================
#  Import your symbolic FK and Jacobian builders
#  Make sure this file is in the same package / directory
# ============================================================
from python_controllers.jacobian import build_numeric_functions
from rclpy.qos import QoSProfile, ReliabilityPolicy

qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)

# ============================================================
#  Test parameters — edit these
# ============================================================
V_DESIRED  = np.array([0.1, 0.0, 0.0])   # m/s in world frame (X axis)
DURATION   = 2                           # seconds to run
TIMER_PERIOD = 0.02                        # seconds (25 Hz, same as example)
N_JOINTS   = 5                             # arm joints (excluding gripper)


class JacobianVelocityControl(Node):

    def __init__(self, fk, J_lin):
        super().__init__('jacobian_velocity_control')

        # Numeric FK and Jacobian functions from your jacobian.py
        self._fk    = fk
        self._J_lin = J_lin

        # Current joint angles — updated by subscriber
        self._theta         = None   # unknown until first message arrives
        self._theta_initial = None   # recorded at t=0 for comparison at end´
        self._done = False
 
   
        # Time tracking
        self._t_elapsed = 0.0
        self._running   = False      # only start once we have joint angles

        # Subscriber: reads current joint angles from simulation
        self._sub = self.create_subscription(
            JointState,
            '/joint_states',
            self._joint_state_callback,
            qos          # <-- replace the 10 here
        )

        # Publisher: sends joint velocity commands to simulation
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

    # ----------------------------------------------------------
    #  Subscriber callback — runs every time /joint_states publishes
    # ----------------------------------------------------------
    def _joint_state_callback(self, msg):
        """
        Reads the first N_JOINTS values from /joint_states.
        Assumes joint ordering matches your FK convention.
        """
        if len(msg.position) < N_JOINTS:
            return

        self._theta = np.array(msg.position[:N_JOINTS], dtype=float)

        # Record starting position once
        if self._theta_initial is None:
            self._theta_initial = self._theta.copy()
            pos_start = self._fk(self._theta_initial)[:3]
            self.get_logger().info(
                f'Initial joint angles (rad): {np.round(self._theta_initial, 4).tolist()}\n'
                f'Initial end-effector pos  : {np.round(pos_start, 4).tolist()}'
            )
            self._running = True

    # ----------------------------------------------------------
    #  Timer callback — resolved-rate control step at 25 Hz
    # ----------------------------------------------------------
    def _timer_callback(self):
        msg   = JointTrajectory()
        point = JointTrajectoryPoint()

        # Wait until we have received at least one joint state
        if not self._running or self._theta is None:
            point.velocities = [0.0] * (N_JOINTS + 1)   # +1 for gripper
            msg.points = [point]
            self._pub.publish(msg)
            return

        if self._t_elapsed < DURATION:
            # ---- Resolved-rate control step ----

            # 1. Jacobian at current configuration (read from simulation)
            Jl = self._J_lin(self._theta)           # [3x5]

            # 2. Pseudoinverse — minimum-norm joint velocity solution
            Jl_pinv = np.linalg.pinv(Jl)            # [5x3]

            # 3. Map desired Cartesian velocity -> joint velocities
            theta_dot = Jl_pinv @ V_DESIRED          # [5]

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
            # Duration reached — stop and report
            point.velocities = [0.0] * (N_JOINTS + 1)
            if not self._done:
                self._report_final()
                self._done = True

        msg.header.stamp = self.get_clock().now().to_msg()
        msg.points = [point]
        self._pub.publish(msg)

    # ----------------------------------------------------------
    #  Final report — compare actual vs predicted displacement
    # ----------------------------------------------------------
    def _report_final(self):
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
            f'{"="*55}\n'
            f'  If error < ~1 cm  -> Jacobian is correct\n'
            f'  If error is large -> check FK joint ordering or signs\n'
            f'{"="*55}'
        )


# ============================================================
#  Main
# ============================================================
def main(args=None):
    rclpy.init(args=args)

    print("Building FK and Jacobian functions (one-time cost)...")
    fk, J_lin, _ = build_numeric_functions()
    print("Done. Starting node.\n")

    node = JacobianVelocityControl(fk, J_lin)
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()