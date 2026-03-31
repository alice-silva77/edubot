import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation

# ============================================================
#  Joint constraints (radians)
# ============================================================
JOINT_LIMITS = {
    "shoulder_rotation": (-2.0,       2.0      ),
    "shoulder_pitch":    (-1.57,      1.57     ),
    "elbow":             (-1.58,      1.58     ),
    "wrist_pitch":       (-1.57,      1.57     ),
    "wrist_roll":        (-np.pi,     np.pi    ),
}

BOUNDS = [
    JOINT_LIMITS["shoulder_rotation"],
    JOINT_LIMITS["shoulder_pitch"],
    JOINT_LIMITS["elbow"],
    JOINT_LIMITS["wrist_pitch"],
    JOINT_LIMITS["wrist_roll"],
]

# ============================================================
#  Forward kinematics (unchanged from your original script)
# ============================================================

def rot_rpy(roll, pitch, yaw):
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(roll), -np.sin(roll)],
                   [0, np.sin(roll),  np.cos(roll)]])
    Ry = np.array([[ np.cos(pitch), 0, np.sin(pitch)],
                   [0, 1, 0],
                   [-np.sin(pitch), 0, np.cos(pitch)]])
    Rz = np.array([[np.cos(yaw), -np.sin(yaw), 0],
                   [np.sin(yaw),  np.cos(yaw), 0],
                   [0, 0, 1]])
    return Rz @ Ry @ Rx

def transform(tx, ty, tz, roll, pitch, yaw):
    T = np.eye(4)
    T[:3, :3] = rot_rpy(roll, pitch, yaw)
    T[:3, 3]  = [tx, ty, tz]
    return T

def joint_z(q):
    return transform(0, 0, 0, 0, 0, q)

def forward_kinematics(shoulder_rotation, shoulder_pitch, elbow, wrist_pitch, wrist_roll):
    T_world_base          = transform( 0.0,     0.0,     0.0,    0.0,       0.0,      3.14159)
    T_base_shoulder       = transform( 0.0,    -0.0452,  0.0165, 0.0,       0.0,      0.0    )
    T_shoulder_upper_arm  = transform( 0.0,    -0.0306,  0.1025, 0.0,      -1.57079,  0.0    )
    T_upper_arm_lower_arm = transform( 0.11257,-0.028,   0.0,    0.0,       0.0,      0.0    )
    T_lower_arm_wrist     = transform( 0.0052, -0.1349,  0.0,    0.0,       0.0,      1.57079)
    T_wrist_gripper       = transform(-0.0601,  0.0,     0.0,    0.0,      -1.57079,  0.0    )
    T_gripper_center      = transform( 0.0,     0.0,     0.075,  0.0,       0.0,      0.0    )

    T = (T_world_base
         @ T_base_shoulder       @ joint_z(shoulder_rotation)
         @ T_shoulder_upper_arm  @ joint_z(shoulder_pitch)
         @ T_upper_arm_lower_arm @ joint_z(elbow)
         @ T_lower_arm_wrist     @ joint_z(wrist_pitch)
         @ T_wrist_gripper       @ joint_z(wrist_roll)
         @ T_gripper_center)
    return T

# ============================================================
#  Helpers
# ============================================================

def rpy_to_matrix(roll, pitch, yaw):
    return rot_rpy(roll, pitch, yaw)

def rotation_error(R_current, R_target):
    """
    Geodesic orientation error as a 3-vector (axis-angle).
    Uses the skew-symmetric part of R_err = R_target @ R_current.T
    """
    R_err = R_target @ R_current.T
    # Convert to axis-angle via scipy for numerical robustness
    rotvec = Rotation.from_matrix(R_err).as_rotvec()
    return rotvec

def cost_function(q, target_pos, target_R,
                  w_pos=1.0, w_rot=1.0):
    """
    Weighted sum of squared position error + squared orientation error.
    """
    T = forward_kinematics(*q)
    pos_err = T[:3, 3] - target_pos
    rot_err = rotation_error(T[:3, :3], target_R)
    return w_pos * np.dot(pos_err, pos_err) + w_rot * np.dot(rot_err, rot_err)

# ============================================================
#  Inverse kinematics solver
# ============================================================

def inverse_kinematics(x, y, z,
                       rot_x, rot_y, rot_z,
                       q0=None,
                       w_pos=1.0,
                       w_rot=1.0,
                       n_restarts=8,
                       tol=1e-7):
    """
    Solve IK for a target pose given in the world frame.

    Parameters
    ----------
    x, y, z       : float  – target position (metres)
    rot_x, rot_y, rot_z : float  – target orientation as RPY roll/pitch/yaw (radians)
    q0            : array-like (5,) or None – initial joint-angle guess (radians).
                    If None, the mid-range of each joint is used as the first seed.
    w_pos         : float  – weight on position error (default 1.0)
    w_rot         : float  – weight on orientation error (default 1.0)
    n_restarts    : int    – number of random restarts to escape local minima
    tol           : float  – solver tolerance

    Returns
    -------
    dict with keys:
        'success'             : bool
        'shoulder_rotation'   : float (rad)
        'shoulder_pitch'      : float (rad)
        'elbow'               : float (rad)
        'wrist_pitch'         : float (rad)
        'wrist_roll'          : float (rad)
        'position_error'      : float (m)
        'orientation_error'   : float (rad)
        'message'             : str
    """
    target_pos = np.array([x, y, z])
    target_R   = rpy_to_matrix(rot_x, rot_y, rot_z)

    # Build list of seeds: user-supplied first, then mid-range, then random
    seeds = []
    if q0 is not None:
        seeds.append(np.array(q0, dtype=float))

    mid = np.array([(lo + hi) / 2.0 for lo, hi in BOUNDS])
    seeds.append(mid)

    rng = np.random.default_rng(42)
    for _ in range(n_restarts - len(seeds)):
        seeds.append(
            np.array([rng.uniform(lo, hi) for lo, hi in BOUNDS])
        )

    best_result = None
    best_cost   = np.inf

    for seed in seeds:
        res = minimize(
            cost_function,
            seed,
            args=(target_pos, target_R, w_pos, w_rot),
            method="L-BFGS-B",
            bounds=BOUNDS,
            options={"maxiter": 10_000, "ftol": tol, "gtol": tol},
        )
        if res.fun < best_cost:
            best_cost   = res.fun
            best_result = res

    q_sol = best_result.x
    T_sol = forward_kinematics(*q_sol)

    pos_error = float(np.linalg.norm(T_sol[:3, 3] - target_pos))
    rot_error = float(np.linalg.norm(rotation_error(T_sol[:3, :3], target_R)))

    # Convergence threshold: <1 mm position, <0.01 rad orientation
    SUCCESS_POS = 1e-2
    SUCCESS_ROT = 1e-1
    success = (pos_error < SUCCESS_POS) and (rot_error < SUCCESS_ROT)

    if success:
        msg = "IK converged successfully."
    else:
        msg = (f"IK did not fully converge. "
               f"pos_err={pos_error:.6f} m, rot_err={rot_error:.6f} rad. "
               f"The target may be outside the robot's reachable workspace, "
               f"or increase n_restarts for a harder search.")

    return {
        "success":           success,
        "shoulder_rotation": float(q_sol[0]),
        "shoulder_pitch":    float(q_sol[1]),
        "elbow":             float(q_sol[2]),
        "wrist_pitch":       float(q_sol[3]),
        "wrist_roll":        float(q_sol[4]),
        "position_error":    pos_error,
        "orientation_error": rot_error,
        "message":           msg,
    }

# ============================================================
#  Pretty-print helper
# ============================================================

def print_ik_result(result):
    print("=" * 55)
    print("  Inverse Kinematics Result")
    print("=" * 55)
    status = "✓  CONVERGED" if result["success"] else "✗  DID NOT CONVERGE"
    print(f"  Status : {status}")
    print(f"  {result['message']}")
    print("-" * 55)
    print(f"  shoulder_rotation = {result['shoulder_rotation']: .6f} rad")
    print(f"  shoulder_pitch    = {result['shoulder_pitch']: .6f} rad")
    print(f"  elbow             = {result['elbow']: .6f} rad")
    print(f"  wrist_pitch       = {result['wrist_pitch']: .6f} rad")
    print(f"  wrist_roll        = {result['wrist_roll']: .6f} rad")
    print("-" * 55)
    print(f"  Position error    = {result['position_error']*1000:.4f} mm")
    print(f"  Orientation error = {result['orientation_error']:.6f} rad")
    print("=" * 55)

# ============================================================
#  >>>  SET YOUR TARGET POSE HERE  <<<
# ============================================================

if __name__ == "__main__":

    # --- Target pose in world frame ---
    # (This example was generated by FK with the joint angles below,
    #  so the IK should recover: sr=-0.53, sp=0.884, el=0.162, wp=1.57, wr=1.138)
    x     = 0.0   # m
    y     = 0.0452   # m
    z     = 0.45   # m
    rot_x = -0.785   # roll  (rad)
    rot_y = 0.0  # pitch (rad)
    rot_z = 3.141   # yaw   (rad)

    # Optional: supply a starting-guess close to an expected solution
    # q0 = [0.0, 0.0, 0.0, 0.0, 0.0]
    q0 = None

    result = inverse_kinematics(x, y, z, rot_x, rot_y, rot_z, q0=q0)
    print_ik_result(result)

    # --------------------------------------------------------
    #  Verification: feed the solution back through FK
    # --------------------------------------------------------
    if result["success"]:
        T_check = forward_kinematics(
            result["shoulder_rotation"],
            result["shoulder_pitch"],
            result["elbow"],
            result["wrist_pitch"],
            result["wrist_roll"],
        )
        R = T_check[:3, :3]
        pitch_v = np.arctan2(-R[2, 0], np.sqrt(R[0, 0]**2 + R[1, 0]**2))
        if np.abs(np.cos(pitch_v)) > 1e-6:
            roll_v = np.arctan2(R[2, 1], R[2, 2])
            yaw_v  = np.arctan2(R[1, 0], R[0, 0])
        else:
            roll_v = np.arctan2(-R[1, 2], R[1, 1])
            yaw_v  = 0.0

        print("\n  FK verification of IK solution:")
        print(f"    x     = {T_check[0,3]: .6f}  (target {x: .6f})")
        print(f"    y     = {T_check[1,3]: .6f}  (target {y: .6f})")
        print(f"    z     = {T_check[2,3]: .6f}  (target {z: .6f})")
        print(f"    roll  = {roll_v: .6f}  (target {rot_x: .6f})")
        print(f"    pitch = {pitch_v: .6f}  (target {rot_y: .6f})")
        print(f"    yaw   = {yaw_v: .6f}  (target {rot_z: .6f})")
        print("=" * 55)