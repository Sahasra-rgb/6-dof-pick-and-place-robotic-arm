"""DH forward kinematics and damped-least-squares inverse kinematics (any DOF).

THE DH TABLE BELOW IS THE SINGLE SOURCE OF TRUTH. If you change it, regenerate the
URDF:  python3 -m arm_sim.generate_urdf   (see README).
"""
import numpy as np

# Standard DH rows: (a [m], alpha [rad], d [m], theta_offset [rad]) - PUMA-like 6-DOF
DH = [
    (0.000,  np.pi / 2, 0.40, 0.0),
    (0.425,  0.0,       0.00, 0.0),
    (0.039,  np.pi / 2, 0.00, 0.0),
    (0.000, -np.pi / 2, 0.40, 0.0),
    (0.000,  np.pi / 2, 0.00, 0.0),
    (0.000,  0.0,       0.10, 0.0),
]
JOINT_NAMES = [f"joint{i + 1}" for i in range(len(DH))]
LIMITS = np.deg2rad([[-170, 170], [-120, 120], [-150, 150],
                     [-180, 180], [-120, 120], [-360, 360]])
VEL_LIMIT = 2.0  # rad/s (also written into the URDF)

# ---- two-finger parallel gripper (mounted on tool0, fingers point along tool +z = down) -------
FINGER_NAMES = ["finger_left_joint", "finger_right_joint"]
ALL_JOINT_NAMES = JOINT_NAMES + FINGER_NAMES
PALM_T, PALM_X, PALM_W = 0.03, 0.05, 0.13
FINGER_L, FINGER_T, FINGER_W = 0.07, 0.012, 0.02
OPEN_HALF = 0.045
GRIP_OPEN, GRIP_CLOSED = 0.0, 0.02
GRIP_MAX = 0.045
GRIP_VEL = 0.2
TOOL_REACH = PALM_T + FINGER_L
HOME = np.deg2rad([0, 35, -15, 0, -20, 0])


def dh_matrix(a, alpha, d, theta):
    """Standard transformation matrix  i-1_T_i  (the matrix on the project slide)."""
    ct, st, ca, sa = np.cos(theta), np.sin(theta), np.cos(alpha), np.sin(alpha)
    return np.array([[ct, -st * ca,  st * sa, a * ct],
                     [st,  ct * ca, -ct * sa, a * st],
                     [0.0, sa,       ca,      d],
                     [0.0, 0.0,      0.0,     1.0]])


def fk(q):
    T = np.eye(4)
    for (a, alpha, d, off), th in zip(DH, q):
        T = T @ dh_matrix(a, alpha, d, th + off)
    return T


def rot_error(R_target, R_current):
    Re = R_target @ R_current.T
    return 0.5 * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])


def jacobian(q, eps=1e-6):
    T0 = fk(q)
    J = np.zeros((6, len(q)))
    for i in range(len(q)):
        dq = np.array(q, float)
        dq[i] += eps
        T1 = fk(dq)
        J[:3, i] = (T1[:3, 3] - T0[:3, 3]) / eps
        J[3:, i] = rot_error(T1[:3, :3], T0[:3, :3]) / eps
    return J


def _ik_once(T_target, q0, tol, max_iter, lam):
    q = np.array(q0, float)
    for _ in range(max_iter):
        T = fk(q)
        e = np.hstack([T_target[:3, 3] - T[:3, 3],
                       rot_error(T_target[:3, :3], T[:3, :3])])
        if np.linalg.norm(e) < tol:
            return q, True
        J = jacobian(q)
        dq = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(6), e)
        q = np.clip(q + dq, LIMITS[:, 0], LIMITS[:, 1])
    return q, False


def ik(T_target, q0, tol=1e-5, max_iter=1000, lam=0.05, restarts=8, seed=0):
    """Numerical IK. Returns (q, converged). Falls back to random restarts near q0."""
    q, ok = _ik_once(T_target, q0, tol, max_iter, lam)
    if ok:
        return q, True
    rng = np.random.default_rng(seed)
    for _ in range(restarts):
        q, ok = _ik_once(T_target, np.array(q0) + rng.uniform(-0.5, 0.5, len(q0)),
                         tol, max_iter, lam)
        if ok:
            return q, True
    return q, False


def pose(x, y, z):
    """Tool pointing straight down at (x, y, z) in the base frame."""
    T = np.eye(4)
    T[:3, :3] = np.diag([1.0, -1.0, -1.0])
    T[:3, 3] = [x, y, z]
    return T
