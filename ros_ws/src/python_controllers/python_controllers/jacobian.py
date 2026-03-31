import numpy as np
from sympy import (pprint, symbols, cos, sin, pi, eye, Matrix,
                   trigsimp, lambdify, atan2, sqrt, diff, latex)
from python_controllers.fwd_complete import (forward_kinematics_symbolic, rot_rpy, transform, joint_z, pose_vector_from_T)

# ============================================================
#  Symbolic joint variables
# ============================================================
theta_1, theta_2, theta_3, theta_4, theta_5 = symbols(
    'theta_1 theta_2 theta_3 theta_4 theta_5',
    real=True
)

JOINTS = [theta_1, theta_2, theta_3, theta_4, theta_5]


# ============================================================
#  Build symbolic Jacobians, then lambdify for fast numerics
#
#  lambdify converts a SymPy expression into a NumPy function.
#  This is critical for the control loop — evaluating symbolic
#  expressions at every timestep would be extremely slow.
# ============================================================

def build_numeric_functions():
    """
    Returns fast numerical functions:
        fk(theta)      -> [x, y, z, roll, pitch, yaw]   (6,)
        J_lin(theta)   -> linear Jacobian               (3, 5)
        J_rot(theta)   -> rotational Jacobian           (3, 5)
    """
    print("Building symbolic FK and Jacobian (one-time cost)...")

    T_sym  = trigsimp(forward_kinematics_symbolic())
    pose   = pose_vector_from_T(T_sym)

    # Full analytic Jacobian then split
    J_full = Matrix([[diff(p, q) for q in JOINTS] for p in pose])
    J_full = trigsimp(J_full)

    J_lin_sym = J_full[:3, :]   # d(x,y,z)/dtheta
    J_rot_sym = J_full[3:, :]   # d(rpy)/dtheta

    print("\nSymbolic Linear Jacobian:")
    pprint(J_lin_sym)
    print(latex(J_lin_sym))

    print("\nSymbolic Rotational Jacobian:")
    pprint(J_rot_sym)
    print(latex(J_rot_sym))

    args = JOINTS

    # lambdify returns numpy arrays — squeeze removes redundant dims
    fk_fn    = lambdify(args, pose,       'numpy')
    J_lin_fn = lambdify(args, J_lin_sym,  'numpy')
    J_rot_fn = lambdify(args, J_rot_sym,  'numpy')

    def fk(theta):
        return np.array(fk_fn(*theta), dtype=float).flatten()

    def J_lin(theta):
        return np.array(J_lin_fn(*theta), dtype=float).reshape(3, 5)

    def J_rot(theta):
        return np.array(J_rot_fn(*theta), dtype=float).reshape(3, 5)

    print("Done.\n")
    return fk, J_lin, J_rot


# ============================================================
#  Resolved-rate velocity controller
#
#  At each timestep:
#    1. Evaluate J_lin at current theta              [3x5]
#    2. Compute pseudoinverse J_lin^+                [5x3]
#    3. Map desired Cartesian velocity -> joint vel: theta_dot = J_lin^+ @ v_d
#    4. Integrate: theta += theta_dot * dt
#
#  The pseudoinverse (np.linalg.pinv) handles the redundancy
#  of the 5-DOF arm — it finds the minimum-norm joint velocity
#  solution. The Moore-Penrose pseudoinverse (via SVD) gives the
#  minimum-norm joint velocity solution exactly.
# ============================================================

def resolved_rate_control(fk, J_lin, theta_start,
                          v_desired, duration,
                          dt=0.01):
    """
    Drives the end-effector at a constant Cartesian velocity v_desired (m/s)
    for `duration` seconds using resolved-rate control.

    Parameters
    ----------
    fk          : callable  theta -> pose [6]
    J_lin       : callable  theta -> linear Jacobian [3x5]
    theta_start : np.array  initial joint angles [5]
    v_desired   : np.array  desired end-effector velocity [3]  (m/s, world frame)
    duration    : float     seconds to run
    dt          : float     timestep (s)

    Returns
    -------
    t_hist     : (N,)   time stamps
    pos_hist   : (N,3)  end-effector positions
    theta_hist : (N,5)  joint angles
    """
    theta = theta_start.copy()
    v_d   = np.array(v_desired, dtype=float)

    t_hist     = []
    pos_hist   = []
    theta_hist = []

    t = 0.0
    steps = int(duration / dt)

    for _ in range(steps):
        # Current end-effector position
        pose = fk(theta)
        pos  = pose[:3]

        t_hist.append(t)
        pos_hist.append(pos.copy())
        theta_hist.append(theta.copy())

        # Linear Jacobian at current configuration
        Jl = J_lin(theta)                          # [3x5]

        # Moore-Penrose pseudoinverse via SVD: J^+ = V Sigma^+ U^T
        # Gives the minimum-norm joint velocity solution: of all theta_dot
        # that satisfy J @ theta_dot = v_d, this picks the one with
        # the smallest ||theta_dot||. Blows up near singularities —
        # add damping if that becomes an issue.
        Jl_pinv = np.linalg.pinv(Jl)               # [5x3]

        # Resolved-rate: theta_dot = J^+ @ v_desired
        theta_dot = Jl_pinv @ v_d                  # [5]

        # Euler integration
        theta = theta + theta_dot * dt
        t    += dt

    return (np.array(t_hist),
            np.array(pos_hist),
            np.array(theta_hist))


# ============================================================
#  Main — example: move +5 cm/s along X for 1 second
# ============================================================

if __name__ == "__main__":

    fk, J_lin, J_rot = build_numeric_functions()

    # Start at home configuration
    theta0 = np.zeros(5)

    # Desired velocity: 5 cm/s along world X axis
    v_d = np.array([0.05, 0.0, 0.0])

    print(f"Start position : {fk(theta0)[:3]}")
    print(f"Desired velocity: {v_d}  m/s")
    print(f"Duration        : 1.0 s  ->  expected travel: {np.linalg.norm(v_d) * 1.0 * 100:.1f} cm\n")

    t_hist, pos_hist, theta_hist = resolved_rate_control(
        fk, J_lin,
        theta_start = theta0,
        v_desired   = v_d,
        duration    = 1.0,
        dt          = 0.01,

    )

    print("=" * 50)
    print("  Trajectory summary")
    print("=" * 50)
    print(f"  Start  position : {pos_hist[0]}")
    print(f"  End    position : {pos_hist[-1]}")
    print(f"  Actual travel   : {np.linalg.norm(pos_hist[-1] - pos_hist[0])*100:.2f} cm")

    # Check velocity consistency along the path
    velocities = np.diff(pos_hist, axis=0) / 0.01
    speeds     = np.linalg.norm(velocities, axis=1)
    print(f"\n  Speed  mean : {speeds.mean()*100:.3f} cm/s")
    print(f"  Speed  std  : {speeds.std()*100:.4f} cm/s  (lower = more constant)")

    # Joint angle excursions
    print("\n  Joint angle excursions (rad):")
    for i in range(5):
        excursion = theta_hist[-1, i] - theta_hist[0, i]
        print(f"    theta_{i+1}: {excursion:+.4f} rad")