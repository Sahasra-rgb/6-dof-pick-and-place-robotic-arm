"""Pick-and-place task planning with cubic joint-space segments (zero velocity at segment ends).
The gripper closes during "grasp" and opens during "release", while the arm holds still."""
import os
import numpy as np
from .kinematics import (fk, ik, pose, HOME, JOINT_NAMES, ALL_JOINT_NAMES, TOOL_REACH,
                         GRIP_OPEN, GRIP_CLOSED, OPEN_HALF)

PICK_XY = (0.50, 0.20)
PLACE_XY = (0.40, -0.30)
CUBE = 0.05
assert abs(2 * (OPEN_HALF - GRIP_CLOSED) - CUBE) < 1e-9, "closed gripper must be flush on the box"
Z_GRASP = TOOL_REACH + 0.008
Z_HOVER = 0.30
DT = 0.02


def _cubic(a, b, T, dt):
    n = max(1, int(round(T / dt)))
    t = np.arange(1, n + 1)[:, None] * dt
    s = 3 * (t / T) ** 2 - 2 * (t / T) ** 3
    return a + s * (b - a)


def _hold(a, T, dt):
    return np.tile(a, (max(1, int(round(T / dt))), 1))


def plan(q_start=None, dt=DT):
    """Returns dict: t, q (N,6), g (N,) finger travel, phases, max_ik_err_mm, converged."""
    q_start = HOME.copy() if q_start is None else np.array(q_start, float)
    px, py = PICK_XY
    qx, qy = PLACE_XY
    O, C = GRIP_OPEN, GRIP_CLOSED
    steps = [
        ("approach_pick", pose(px, py, Z_HOVER), 3.0, O),
        ("descend_pick", pose(px, py, Z_GRASP), 1.5, O),
        ("grasp", None, 0.8, C),
        ("lift_pick", pose(px, py, Z_HOVER), 1.5, C),
        ("transfer", pose(qx, qy, Z_HOVER), 3.0, C),
        ("descend_place", pose(qx, qy, Z_GRASP), 1.5, C),
        ("release", None, 0.8, O),
        ("lift_place", pose(qx, qy, Z_HOVER), 1.5, O),
        ("return_home", "home", 3.0, O),
    ]
    q_cur, g_cur = q_start, np.array([O])
    cq, cg, phases, t_now = [q_start[None]], [g_cur[None]], [], 0.0
    errs, ok_all = [], True
    if not np.allclose(q_start, HOME):
        cq.append(_cubic(q_start, HOME, 3.0, dt)); cg.append(_hold(g_cur, 3.0, dt))
        phases.append(("start_to_home", t_now, t_now + 3.0))
        t_now += 3.0
        q_cur = HOME.copy()
    for name, target, T, g_end in steps:
        if target is None:
            sq = _hold(q_cur, T, dt)
        else:
            if isinstance(target, str):
                q_next, ok, err = HOME.copy(), True, 0.0
            else:
                q_next, ok = ik(target, q_cur)
                err = np.linalg.norm(fk(q_next)[:3, 3] - target[:3, 3]) * 1000.0
            ok_all &= ok
            errs.append(err)
            sq = _cubic(q_cur, q_next, T, dt)
            q_cur = q_next
        g_next = np.array([g_end])
        sg = _cubic(g_cur, g_next, T, dt) if g_end != g_cur[0] else _hold(g_cur, T, dt)
        g_cur = g_next
        cq.append(sq); cg.append(sg)
        phases.append((name, t_now, t_now + T))
        t_now += T
    q = np.vstack(cq)
    g = np.vstack(cg).ravel()
    t = np.arange(len(q)) * dt
    return dict(t=t, q=q, g=g, phases=phases, max_ik_err_mm=max(errs), converged=ok_all, dt=dt)


def save_results(p, out_dir):
    """Write trajectory.csv, metrics.txt and trajectory.png (for the report)."""
    out_dir = os.path.expanduser(out_dir)
    os.makedirs(out_dir, exist_ok=True)
    t, q, g, dt = p["t"], p["q"], p["g"], p["dt"]
    vel = np.gradient(q, dt, axis=0)
    np.savetxt(os.path.join(out_dir, "trajectory.csv"), np.column_stack([t, q, g, g]),
               delimiter=",", header="t," + ",".join(ALL_JOINT_NAMES), comments="")
    with open(os.path.join(out_dir, "metrics.txt"), "w") as f:
        f.write(f"max end-effector IK error: {p['max_ik_err_mm']:.5f} mm (requirement < 1 mm)\n")
        f.write(f"all IK solved: {p['converged']}\n")
        f.write(f"max joint velocity: {np.abs(vel).max():.3f} rad/s\n")
        f.write(f"total duration: {t[-1]:.1f} s\n")
        for n, a, b in p["phases"]:
            f.write(f"phase {n}: {a:.1f}-{b:.1f} s\n")
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(3, 1, figsize=(9, 8), sharex=True)
        ax[0].plot(t, np.rad2deg(q)); ax[0].set_ylabel("angle (deg)"); ax[0].set_title("Joint trajectory")
        ax[1].plot(t, np.rad2deg(vel)); ax[1].set_ylabel("velocity (deg/s)")
        ax[1].set_title("Joint velocity (smooth, no jitter)")
        ax[2].plot(t, 2 * (OPEN_HALF - g) * 1000); ax[2].set_ylabel("gripper opening (mm)")
        ax[2].set_xlabel("time (s)"); ax[2].set_title("Gripper")
        for n, a, _ in p["phases"]:
            ax[0].axvline(a, color="gray", lw=0.4)
        ax[0].legend(JOINT_NAMES, ncol=6, fontsize=7, loc="upper center")
        plt.tight_layout(); plt.savefig(os.path.join(out_dir, "trajectory.png"), dpi=130); plt.close(fig)
    except ImportError:
        pass
    return out_dir
