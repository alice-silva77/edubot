import sys
from pathlib import Path

# Add install directory to path so imports work when script is run directly
_install_dir = Path(__file__).parent.parent.parent.parent / "install"
if _install_dir.exists():
    sys.path.insert(0, str(_install_dir))

# Derives Jacobian matrix symbolically and produces fast numerical functions
import numpy as np
from sympy import (pprint, symbols, cos, sin, pi, eye, Matrix,
                   trigsimp, lambdify, atan2, sqrt, diff, latex)
from python_controllers.fwd_complete import (forward_kinematics_symbolic, rot_rpy, transform, joint_z, pose_vector_from_T)


# Symbolic joint variables
theta_1, theta_2, theta_3, theta_4, theta_5 = symbols(
    'theta_1 theta_2 theta_3 theta_4 theta_5',
    real=True
)

JOINTS = [theta_1, theta_2, theta_3, theta_4, theta_5]


# Jacobian derivation and numerical function builders

def build_numeric_functions():
    """Derive Jacobian symbolically, return numerical functions.
    
    Returns:
        fk(theta)      -> pose [x, y, z, roll, pitch, yaw]
        J_lin(theta)   -> linear Jacobian [3×5]
        J_rot(theta)   -> rotational Jacobian [3×5]
    """
    print("Building symbolic FK and Jacobian functions(one-time cost)")

    # Simplify forward kinematics matrix symbolically
    T_sym  = trigsimp(forward_kinematics_symbolic())
    pose   = pose_vector_from_T(T_sym)

    # Derive Jacobian: J[i,j] = ∂pose[i]/∂theta[j]
    J_full = Matrix([[diff(p, q) for q in JOINTS] for p in pose])
    J_full = trigsimp(J_full)

    # Split into linear (position) and rotational (orientation) parts
    J_lin_sym = J_full[:3, :]   # ∂(x,y,z)/∂θ
    J_rot_sym = J_full[3:, :]   # ∂(roll,pitch,yaw)/∂θ

    print("\nSymbolic Linear Jacobian:")
    pprint(J_lin_sym)
    print(latex(J_lin_sym))

    print("\nSymbolic Rotational Jacobian:")
    pprint(J_rot_sym)
    print(latex(J_rot_sym))

    args = JOINTS

    # Convert to fast numpy functions via lambdify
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


#Velocity control implementation

def resolved_rate_control(fk, J_lin, theta_start,
                          v_desired, duration, dt=0.01):
    """Simulate velocity control: integrate theta_dot = J^+ @ v_desired."""
    theta = theta_start.copy()
    v_d   = np.array(v_desired, dtype=float)

    t_hist     = []
    pos_hist   = []
    theta_hist = []

    t = 0.0
    steps = int(duration / dt)

    for _ in range(steps):
        # Record state
        pose = fk(theta)
        pos  = pose[:3]
        t_hist.append(t)
        pos_hist.append(pos.copy())
        theta_hist.append(theta.copy())

        # Compute joint velocity via pseudoinverse
        Jl = J_lin(theta)                    # linear Jacobian [3×5]
        Jl_pinv = np.linalg.pinv(Jl)         # pseudoinverse [5×3]
        theta_dot = Jl_pinv @ v_d            # velocity command [5]

        # Euler step
        theta = theta + theta_dot * dt
        t    += dt

    return (np.array(t_hist),
            np.array(pos_hist),
            np.array(theta_hist))



if __name__ == "__main__":
    # Test velocity control from home configuration
    fk, J_lin, J_rot = build_numeric_functions()

    theta0 = np.zeros(5)
    v_d = np.array([0.05, 0.0, 0.0])   # 5 cm/s along X

    print(f"Start position : {fk(theta0)[:3]}")
    print(f"Desired velocity: {v_d} m/s")
    print(f"Duration       : 1.0 s\n")

    t_hist, pos_hist, theta_hist = resolved_rate_control(
        fk, J_lin,
        theta_start=theta0,
        v_desired=v_d,
        duration=1.0,
        dt=0.01,
    )

    print("=" * 50)
    print("  Trajectory summary")
    print("=" * 50)
    print(f"  Start position  : {pos_hist[0]}")
    print(f"  End position    : {pos_hist[-1]}")
    print(f"  Actual travel   : {np.linalg.norm(pos_hist[-1] - pos_hist[0])*100:.2f} cm")
    print(f"  Desired travel  : {np.linalg.norm(v_d)*1.0*100:.2f} cm")
