from sympy import (symbols, cos, sin, pi, eye, Matrix,
                   simplify, trigsimp, pprint, atan2, sqrt)


# ============================================================
#  Symbolic joint variables
# ============================================================
theta_1, theta_2, theta_3, theta_4, theta_5 = symbols(
    'theta_1 theta_2 theta_3 theta_4 theta_5',
    real=True
)


# ============================================================
#  Helpers
# ============================================================

def rot_rpy(roll, pitch, yaw):
    Rx = Matrix([
        [1,          0,           0],
        [0, cos(roll), -sin(roll)],
        [0, sin(roll),  cos(roll)],
    ])
    Ry = Matrix([
        [ cos(pitch), 0, sin(pitch)],
        [          0, 1,          0],
        [-sin(pitch), 0, cos(pitch)],
    ])
    Rz = Matrix([
        [cos(yaw), -sin(yaw), 0],
        [sin(yaw),  cos(yaw), 0],
        [       0,         0, 1],
    ])
    return Rz * Ry * Rx


def transform(tx, ty, tz, roll, pitch, yaw):
    R = rot_rpy(roll, pitch, yaw)
    T = eye(4)
    T[:3, :3] = R
    T[:3,  3] = Matrix([tx, ty, tz])
    return T


def joint_z(q):
    """Pure rotation about the local Z axis."""
    return transform(0, 0, 0, 0, 0, q)


def pose_vector_from_T(T):
    """
    Extract a 6x1 pose vector [x, y, z, roll, pitch, yaw] from a 4x4
    homogeneous transformation matrix T.

    Position  : directly from the last column T[:3, 3]
    Orientation: ZYX Euler angles from the rotation sub-matrix T[:3, :3]
                 R = Rz(yaw) * Ry(pitch) * Rx(roll)

      pitch = atan2(-R[2,0],  sqrt(R[0,0]**2 + R[1,0]**2))
      roll  = atan2( R[2,1],  R[2,2])   -- valid when cos(pitch) != 0
      yaw   = atan2( R[1,0],  R[0,0])   -- valid when cos(pitch) != 0

    Returns a symbolic Matrix([x, y, z, roll, pitch, yaw]).
    """
    x, y, z = T[0, 3], T[1, 3], T[2, 3]
    R = T[:3, :3]
    roll  = atan2( R[2, 1],  R[2, 2])
    pitch = atan2(-R[2, 0],  sqrt(R[0, 0]**2 + R[1, 0]**2))
    yaw   = atan2( R[1, 0],  R[0, 0])
    return Matrix([x, y, z, roll, pitch, yaw])


# ============================================================
#  Symbolic forward kinematics
# ============================================================

def forward_kinematics_symbolic():
    """
    Returns the symbolic 4x4 homogeneous transformation matrix T
    of the gripper centre in the world frame, as a function of the
    five joint symbols (theta_1 ... theta_5).
    """
    T_world_base          = transform( 0,       0,       0,      0,        0,       pi      )
    T_base_shoulder       = transform( 0,      -0.0452,  0.0165, 0,        0,       0       )
    T_shoulder_upper_arm  = transform( 0,      -0.0306,  0.1025, 0,       -pi/2,    0       )
    T_upper_arm_lower_arm = transform( 0.11257,-0.028,   0,      0,        0,       0       )
    T_lower_arm_wrist     = transform( 0.0052, -0.1349,  0,      0,        0,       pi/2    )
    T_wrist_gripper       = transform(-0.0601,  0,       0,      0,       -pi/2,    0       )
    T_gripper_center      = transform( 0,       0,       0.075,  0,        0,       0       )

    T = (T_world_base
         * T_base_shoulder       * joint_z(theta_1)
         * T_shoulder_upper_arm  * joint_z(theta_2)
         * T_upper_arm_lower_arm * joint_z(theta_3)
         * T_lower_arm_wrist     * joint_z(theta_4)
         * T_wrist_gripper       * joint_z(theta_5)
         * T_gripper_center)
    return T


# ============================================================
#  Main
# ============================================================

if __name__ == "__main__":
    print("Computing symbolic forward kinematics  (may take a moment)...\n")
    T_sym = forward_kinematics_symbolic()

    # --------------------------------------------------------
    #  Simplify T first, then extract the pose vector
    #  (trigsimp on the rotation entries cleans up the
    #   expressions before atan2 operates on them)
    # --------------------------------------------------------
    print("Simplifying T matrix (this may take a while)...\n")
    T_simplified = trigsimp(T_sym)

    # --------------------------------------------------------
    #  Combined symbolic pose vector [x, y, z, roll, pitch, yaw]
    # --------------------------------------------------------
    print("=" * 60)
    print("  Simplified pose vector  [x, y, z, roll, pitch, yaw]")
    print("=" * 60)
    pose_sym = pose_vector_from_T(T_simplified)
    pprint(pose_sym)

    # --------------------------------------------------------
    #  Numerical evaluation at an example configuration
    # --------------------------------------------------------
    print("\n" + "=" * 60)
    print("  Numerical check at example joint angles")
    print("=" * 60)
    vals = {
        theta_1: 0.0,
        theta_2:  0.0,
        theta_3:  0.0,
        theta_4:  0.0,
        theta_5:  0.0,
    }

    pose_num = pose_vector_from_T(T_simplified.subs(vals)).evalf(6)

    print("\n  Pose vector  [x(m), y(m), z(m), roll(rad), pitch(rad), yaw(rad)]:")
    labels = ["x    ", "y    ", "z    ", "roll ", "pitch", "yaw  "]
    for label, val in zip(labels, pose_num):
        print(f"    {label} = {val}")