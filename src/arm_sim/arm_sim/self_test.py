"""Requirement checks. Run:  ros2 run arm_sim self_test   (or python3 -m arm_sim.self_test)"""
import os
import sys
import xml.etree.ElementTree as ET
import numpy as np
from .kinematics import (fk, ik, HOME, LIMITS, VEL_LIMIT, DH, PALM_X, PALM_W, PALM_T, FINGER_L, FINGER_T,
                         FINGER_W, OPEN_HALF, GRIP_CLOSED, GRIP_VEL)
from .planner import plan, CUBE, Z_GRASP, PICK_XY, PLACE_XY
from .box import BoxTracker, WAITING, CARRIED, PLACED


def _urdf_path():
    try:
        from ament_index_python.packages import get_package_share_directory
        p = os.path.join(get_package_share_directory("arm_sim"), "urdf", "arm.urdf.xacro")
        if os.path.exists(p):
            return p
    except Exception:
        pass
    return os.path.normpath(os.path.join(os.path.dirname(__file__), "..", "urdf", "arm.urdf.xacro"))


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    Rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def _urdf_fk(path, q):
    root = ET.parse(path).getroot()
    T = np.eye(4)
    k = 0
    for j in root.findall("joint"):
        if j.get("type") not in ("revolute", "fixed") or j.get("name") == "world_fixed":
            continue
        org = j.find("origin")
        xyz = [float(v) for v in org.get("xyz").split()]
        rpy = [float(v) for v in org.get("rpy").split()]
        A = np.eye(4)
        A[:3, :3] = _rpy(*rpy)
        A[:3, 3] = xyz
        T = T @ A
        if j.get("type") == "revolute":
            c, s = np.cos(q[k]), np.sin(q[k])
            Rz = np.eye(4)
            Rz[:2, :2] = [[c, -s], [s, c]]
            T = T @ Rz
            k += 1
    return T


def main():
    results = []
    def check(name, ok, info=""):
        results.append(ok)
        print(f"[{'PASS' if ok else 'FAIL'}] {name} {info}")
    rng = np.random.default_rng(1)
    path = _urdf_path()
    worst = 0.0
    for _ in range(25):
        q = rng.uniform(LIMITS[:, 0], LIMITS[:, 1])
        worst = max(worst, np.abs(_urdf_fk(path, q) - fk(q)).max())
    check("URDF chain matches DH forward kinematics", worst < 1e-5, f"(max diff {worst:.2e}; URDF stores 6 decimals)")
    worst_mm, fails = 0.0, 0
    for _ in range(40):
        qt = HOME + rng.uniform(-0.4, 0.4, 6)
        T = fk(qt)
        qs, ok = ik(T, qt + rng.uniform(-0.3, 0.3, 6))
        fails += (not ok)
        worst_mm = max(worst_mm, np.linalg.norm(fk(qs)[:3, 3] - T[:3, 3]) * 1000)
    check("IK end-effector error < 1 mm", worst_mm < 1.0 and fails == 0, f"(worst {worst_mm:.5f} mm, failures {fails})")
    p = plan()
    check("All pick-and-place IK targets solved < 1 mm", p["converged"] and p["max_ik_err_mm"] < 1.0,
          f"(max {p['max_ik_err_mm']:.5f} mm)")
    q, dt = p["q"], p["dt"]
    vel = np.gradient(q, dt, axis=0)
    jump = np.abs(np.diff(vel, axis=0)).max()
    check("Velocity profile smooth (no jumps)", jump < 0.1, f"(max step {jump:.4f} rad/s per sample)")
    check("Joint velocity within limit", np.abs(vel).max() <= VEL_LIMIT, f"(max {np.abs(vel).max():.3f} rad/s)")
    check("Joint angles within limits", bool(np.all(q >= LIMITS[:, 0] - 1e-9) and np.all(q <= LIMITS[:, 1] + 1e-9)))
    zmin = 1e9
    for qq in q[::10]:
        T = np.eye(4)
        from .kinematics import dh_matrix
        for (a, al, d, off), th in zip(DH, qq):
            T = T @ dh_matrix(a, al, d, th + off)
            zmin = min(zmin, T[2, 3])
    check("Joint frames stay above floor (z >= 0)", zmin >= -1e-6, f"(min z {zmin:.3f} m)")
    g = p["g"]
    bt = BoxTracker()
    seen, worst_gap, cycle_end, states = [], 0.0, False, []
    for qq, gg in zip(q, g):
        tool = fk(qq)[:3, 3]
        cycle_end |= bt.update(tool, gg)
        states.append(bt.state)
        if not seen or seen[-1] != bt.state: seen.append(bt.state)
        if bt.state == CARRIED:
            c = bt.center(tool)
            worst_gap = max(worst_gap, abs(tool[2] - c[2] - (Z_GRASP - CUBE / 2)), np.linalg.norm(tool[:2] - c[:2]))
    holding_closed = all(gg > GRIP_CLOSED - 0.004 for gg, st in zip(g, states) if st == CARRIED)
    check("Box attaches at pick, follows the tool, releases at place",
          seen == [WAITING, CARRIED, PLACED, WAITING] and cycle_end and worst_gap < 1e-9, f"(states {seen})")
    check("Fingers closed on the box for the whole carry", holding_closed)
    bt2, att_err = BoxTracker(), None
    for qq, gg in zip(q, g):
        tool = fk(qq)[:3, 3]
        bt2.update(tool, gg)
        if bt2.state == CARRIED:
            frame, off = bt2.attachment(tool)
            T = fk(qq)
            att_err = np.linalg.norm((T[:3, :3] @ off + T[:3, 3]) - np.array([PICK_XY[0], PICK_XY[1], CUBE / 2]))
            break
    check("Box frame-attachment continuous at pick (no jump)", frame == "gripper_base" and att_err < 0.003,
          f"(jump {att_err * 1000:.2f} mm)")
    check("Gripper speed within limit", np.abs(np.gradient(g, dt)).max() <= GRIP_VEL,
          f"(max {np.abs(np.gradient(g, dt)).max():.3f} m/s)")
    def solids(gv):
        pts = []
        gx = np.linspace(-1, 1, 3); gy = np.linspace(-1, 1, 3); gz = np.linspace(0, 1, 6)
        for sy in (+1, -1):
            cy = sy * (OPEN_HALF + FINGER_T / 2 - gv)
            for a_ in gx:
                for b_ in gy:
                    for c in gz:
                        pts.append([a_ * FINGER_W / 2, cy + b_ * FINGER_T / 2, PALM_T + c * FINGER_L])
        for a_ in np.linspace(-1, 1, 3):
            for b_ in np.linspace(-1, 1, 5):
                for c in (0.0, 1.0):
                    pts.append([a_ * PALM_X / 2, b_ * PALM_W / 2, c * PALM_T])
        return np.array(pts)
    min_z, hits = 1e9, 0
    for i in range(0, len(q), 2):
        T = fk(q[i])
        P = (T[:3, :3] @ solids(g[i]).T).T + T[:3, 3]
        min_z = min(min_z, P[:, 2].min())
        if states[i] in (WAITING, PLACED):
            cx, cy = PICK_XY if states[i] == WAITING else PLACE_XY
            h = CUBE / 2 - 0.0005
            inside = ((np.abs(P[:, 0] - cx) < h) & (np.abs(P[:, 1] - cy) < h) & (P[:, 2] > 0.0005) & (P[:, 2] < CUBE - 0.0005))
            hits += int(inside.any())
    check("Gripper never goes below the floor", min_z > 0.0, f"(lowest point {min_z * 1000:.1f} mm)")
    check("Fingers never penetrate the box while approaching/leaving", hits == 0, f"({hits} bad samples)")
    print("ALL PASSED" if all(results) else "SOME CHECKS FAILED")
    sys.exit(0 if all(results) else 1)


if __name__ == "__main__":
    main()
