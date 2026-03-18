import numpy as np

# Rotation matrices
def rot_x(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([
        [1, 0, 0],
        [0, c, -s],
        [0, s,  c]
    ])

def rot_y(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([
        [ c, 0, s],
        [ 0, 1, 0],
        [-s, 0, c]
    ])

def rot_z(a):
    c, s = np.cos(a), np.sin(a)
    return np.array([
        [c, -s, 0],
        [s,  c, 0],
        [0,  0, 1]
    ])

def rpy_to_rot(roll, pitch, yaw):
    # Fixed XYZ convention written as Rz(yaw) @ Ry(pitch) @ Rx(roll)
    return rot_z(yaw) @ rot_y(pitch) @ rot_x(roll)

def rot_to_rpy(R):
    """
    Convert rotation matrix to fixed XYZ roll-pitch-yaw
    consistent with:
        R = Rz(yaw) @ Ry(pitch) @ Rx(roll)
    """
    pitch = np.arcsin(-R[2, 0])
    cp = np.cos(pitch)

    if abs(cp) > 1e-8:
        roll = np.arctan2(R[2, 1], R[2, 2])
        yaw = np.arctan2(R[1, 0], R[0, 0])
    else:
        roll = 0.0
        yaw = np.arctan2(-R[0, 1], R[1, 1])

    return np.array([roll, pitch, yaw])

def homog(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T

# =========================================================
# Robot model from assignment
# Uses gripper_center as the EE point
# =========================================================
def fk_robot(q):
    q1, q2, q3, q4, q5 = q

    # Fixed transforms from assignment table
    T_world_base = homog(rot_z(np.pi), np.array([0.0, 0.0, 0.0]))
    T_base_shoulder = homog(np.eye(3), np.array([0.0, -0.0452, 0.0165]))
    T_shoulder_upper = homog(rot_y(-1.57079), np.array([0.0, -0.0306, 0.1025]))
    T_upper_lower = homog(np.eye(3), np.array([0.11257, -0.0280, 0.0]))
    T_lower_wrist = homog(rot_z(1.57079), np.array([0.0052, -0.1349, 0.0]))
    T_wrist_gripper = homog(rot_y(-1.57079), np.array([-0.0601, 0.0, 0.0]))
    T_gripper_center = homog(np.eye(3), np.array([0.0, 0.0, 0.075]))

    # Joint rotations: revolute around local z
    T = np.eye(4)
    T = T @ T_world_base
    T = T @ T_base_shoulder @ homog(rot_z(q1), np.zeros(3))
    T = T @ T_shoulder_upper @ homog(rot_z(q2), np.zeros(3))
    T = T @ T_upper_lower @ homog(rot_z(q3), np.zeros(3))
    T = T @ T_lower_wrist @ homog(rot_z(q4), np.zeros(3))
    T = T @ T_wrist_gripper @ homog(rot_z(q5), np.zeros(3))
    T = T @ T_gripper_center

    p = T[:3, 3]
    R = T[:3, :3]
    return p, R, T

#Forward Kinematics 
Twb = np.array([[-1, 0, 0, 0],
                [ 0,-1, 0, 0],
                [ 0, 0, 1, 0],
                [ 0, 0, 0, 1]])

Tbs_fixed = np.array([[1, 0, 0,  0     ],
                      [0, 1, 0, -0.0452],
                      [0, 0, 1,  0.0165],
                      [0, 0, 0,  1     ]])

Tsu_fixed = np.array([[0, 0, -1,  0     ],
                      [0, 1, 0, -0.0306],
                      [1, 0, 0,  0.1025],
                      [0, 0, 0,  1     ]])

Tul_fixed = np.array([[1, 0, 0,  0.11257      ],
                      [0, 1, 0,  -0.028],
                      [0, 0, 1, 0  ],
                      [0, 0, 0,  1      ]])

Tlw_fixed = np.array([[0, -1, 0,  0.0052],
                      [1, 0,  0, -0.1349],
                      [0, 0,  1,  0     ],
                      [0, 0,  0,  1     ]])

Twg_fixed = np.array([[0, 0, -1, -0.0601],
                      [0, 1,  0,  0     ],
                      [1, 0,  0,  0     ],
                      [0, 0,  0,  1     ]])

# =========================================================
# Orientation error
# =========================================================
def orientation_error(R_current, R_target):
    """
    Small-angle orientation error vector.
    """
    R_err = R_target @ R_current.T
    return 0.5 * np.array([
        R_err[2, 1] - R_err[1, 2],
        R_err[0, 2] - R_err[2, 0],
        R_err[1, 0] - R_err[0, 1]
    ])

# =========================================================
# Numerical task Jacobian
# Task = [position(3), selected orientation components]
# =========================================================
def numerical_task_jacobian(q, target_R=None, orient_axes=(0, 1), eps=1e-6):
    p0, R0, _ = fk_robot(q)
    J = np.zeros((3 + len(orient_axes), 5))

    if target_R is None:
        target_R = R0

    e0_full = orientation_error(R0, target_R)

    for i in range(5):
        q_pert = q.copy()
        q_pert[i] += eps

        p1, R1, _ = fk_robot(q_pert)

        dp = (p1 - p0) / eps

        e1_full = orientation_error(R1, target_R)
        de_full = (e1_full - e0_full) / eps

        J[:3, i] = dp
        for k, ax in enumerate(orient_axes):
            J[3 + k, i] = de_full[ax]

    return J

# =========================================================
# Inverse kinematics
# Tracks:
#   - all 3 position coordinates
#   - only 2 orientation components
# because 5 DoF cannot fully control arbitrary 6-DoF pose
# =========================================================
def inverse_kinematics(
    target_pos,
    target_rpy,
    q_init=None,
    q_min=None,
    q_max=None,
    orient_axes=(0, 1),
    max_iter=400,
    pos_tol=5e-3,
    rot_tol=5e-2,
    damping=0.03,
    step_gain=0.6
):
    if q_init is None:
        q = np.zeros(5, dtype=float)
    else:
        q = np.array(q_init, dtype=float)

    if q_min is None:
        q_min = np.array([-1.975, -2.116, -1.736, -1.685, -np.pi])
    if q_max is None:
        q_max = np.array([ 2.172,  1.790,  1.649,  1.793,  np.pi])

    R_target = rpy_to_rot(*target_rpy)

    for it in range(max_iter):
        p_cur, R_cur, _ = fk_robot(q)

        e_pos = target_pos - p_cur
        e_rot_full = orientation_error(R_cur, R_target)
        e_rot = np.array([e_rot_full[i] for i in orient_axes])

        e = np.concatenate([e_pos, e_rot])

        if np.linalg.norm(e_pos) < pos_tol and np.linalg.norm(e_rot) < rot_tol:
            return q, True, {
                "iterations": it,
                "pos_error_norm": float(np.linalg.norm(e_pos)),
                "rot_error_norm": float(np.linalg.norm(e_rot)),
                "final_position": p_cur,
                "tracked_orientation_error": e_rot,
                "full_orientation_error": e_rot_full
            }

        J = numerical_task_jacobian(q, target_R=R_target, orient_axes=orient_axes)

        # Damped least squares
        A = J @ J.T + (damping ** 2) * np.eye(J.shape[0])
        dq = J.T @ np.linalg.solve(A, e)

        q = q + step_gain * dq
        q = np.clip(q, q_min, q_max)

    p_cur, R_cur, _ = fk_robot(q)
    e_pos = target_pos - p_cur
    e_rot_full = orientation_error(R_cur, R_target)
    e_rot = np.array([e_rot_full[i] for i in orient_axes])

    return q, False, {
        "iterations": max_iter,
        "pos_error_norm": float(np.linalg.norm(e_pos)),
        "rot_error_norm": float(np.linalg.norm(e_rot)),
        "final_position": p_cur,
        "tracked_orientation_error": e_rot,
        "full_orientation_error": e_rot_full
    }

# =========================================================
# Verification
# =========================================================
def verify_solution(
    q_sol,
    target_pos,
    target_rpy,
    orient_axes=(0, 1),
    pos_tol=5e-3,
    rot_tol=5e-2
):
    """
    Verify what the returned q actually achieves through FK.
    """
    p_reached, R_reached, _ = fk_robot(q_sol)
    R_target = rpy_to_rot(*target_rpy)

    pos_err_vec = target_pos - p_reached
    pos_err_norm = np.linalg.norm(pos_err_vec)

    rot_err_full = orientation_error(R_reached, R_target)
    rot_err_tracked = np.array([rot_err_full[i] for i in orient_axes])
    rot_err_norm = np.linalg.norm(rot_err_tracked)

    return {
        "reached_position": p_reached,
        "position_error_vector": pos_err_vec,
        "position_error_norm": float(pos_err_norm),
        "tracked_orientation_error": rot_err_tracked,
        "tracked_orientation_error_norm": float(rot_err_norm),
        "full_orientation_error": rot_err_full,
        "position_only_ok": pos_err_norm < pos_tol,
        "full_pose_ok": (pos_err_norm < pos_tol) and (rot_err_norm < rot_tol)
    }

# =========================================================
# Test all assignment poses
# =========================================================
def test_assignment_poses():
    poses = {
        "I":   [0.2, 0.2, 0.2,   0.000,  1.570,  0.650],
        "II":  [0.2, 0.1, 0.4,   0.000,  0.000, -1.570],
        "III": [0.0, 0.0, 0.4,   0.000, -0.785,  1.570],
        "IV":  [0.0, 0.0, 0.07,  3.141,  0.000,  0.000],
        "V":   [0.0, 0.0452, 0.45, -0.785, 0.000, 3.141],
    }

    seeds = [
        np.zeros(5),
        np.array([0.3, -0.2,  0.4,  0.1,  0.0]),
        np.array([-0.4, 0.5, -0.6,  0.2,  0.0]),
        np.array([0.8, -0.8,  0.8, -0.5,  0.2]),
    ]

    results = {}

    for label, pose in poses.items():
        target_pos = np.array(pose[:3], dtype=float)
        target_rpy = np.array(pose[3:], dtype=float)

        best_result = None

        for seed in seeds:
            q_sol, success, info = inverse_kinematics(
                target_pos=target_pos,
                target_rpy=target_rpy,
                q_init=seed,
                orient_axes=(0, 1)
            )

            verification = verify_solution(
                q_sol=q_sol,
                target_pos=target_pos,
                target_rpy=target_rpy,
                orient_axes=(0, 1)
            )

            result = {
                "success": success,
                "q": q_sol,
                "info": info,
                "verification": verification
            }

            if best_result is None:
                best_result = result
            else:
                old_score = (
                    best_result["verification"]["position_error_norm"] +
                    best_result["verification"]["tracked_orientation_error_norm"]
                )
                new_score = (
                    result["verification"]["position_error_norm"] +
                    result["verification"]["tracked_orientation_error_norm"]
                )
                if new_score < old_score:
                    best_result = result

            if success:
                break

        results[label] = best_result

    return results

# =========================================================
# FK -> IK validation on known joints
# =========================================================
def validate_known_joint_pose(q_known):
    p, R, _ = fk_robot(q_known)
    rpy = rot_to_rpy(R)

    q_ik, success, info = inverse_kinematics(
        target_pos=p,
        target_rpy=rpy,
        q_init=q_known.copy(),   # better local consistency test
        orient_axes=(0, 1)
    )

    p2, R2, _ = fk_robot(q_ik)

    return {
        "q_known": q_known,
        "q_ik": q_ik,
        "success": success,
        "p_original": p,
        "p_recovered": p2,
        "position_error": float(np.linalg.norm(p - p2)),
        "tracked_rot_error": float(info["rot_error_norm"])
    }

# =========================================================
# Main
# =========================================================
if __name__ == "__main__":
    # -------- Task 2.1 pose tests --------
    results = test_assignment_poses()

    print("\n=== Task 2.1 IK Results + Verification ===\n")
    for label, result in results.items():
        v = result["verification"]

        print(f"Pose {label}")
        print(f"  IK success flag: {result['success']}")
        print(f"  q [rad]: {np.round(result['q'], 4)}")
        print(f"  iterations: {result['info']['iterations']}")
        print(f"  solver position error norm: {result['info']['pos_error_norm']:.6f}")
        print(f"  solver tracked orientation error norm: {result['info']['rot_error_norm']:.6f}")

        print(f"  reached position: {np.round(v['reached_position'], 4)}")
        print(f"  FK position error vector: {np.round(v['position_error_vector'], 6)}")
        print(f"  FK position error norm: {v['position_error_norm']:.6f}")
        print(f"  FK tracked orientation error: {np.round(v['tracked_orientation_error'], 6)}")
        print(f"  FK tracked orientation error norm: {v['tracked_orientation_error_norm']:.6f}")
        print(f"  FK full orientation error: {np.round(v['full_orientation_error'], 6)}")

        print(f"  position-only reachable? {v['position_only_ok']}")
        print(f"  full pose feasible? {v['full_pose_ok']}")
        print()

    # -------- FK -> IK validation using Pragya's pose --------
    q_pragya = np.array([
        0.18867963594,
       -0.11504855850000001,
       -0.74091271674,
       -0.84062146744,
       -0.00613592312
    ])

    validation = validate_known_joint_pose(q_pragya)

    print("\n=== FK -> IK validation ===\n")
    print("Known joints       :", np.round(validation["q_known"], 6))
    print("Recovered joints   :", np.round(validation["q_ik"], 6))
    print("IK success         :", validation["success"])
    print("Original position  :", np.round(validation["p_original"], 6))
    print("Recovered position :", np.round(validation["p_recovered"], 6))
    print("Position error     :", validation["position_error"])
    print("Tracked rot error  :", validation["tracked_rot_error"])