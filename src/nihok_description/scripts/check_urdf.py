#!/usr/bin/env python3
"""Check a URDF or xacro before it goes into Gazebo: the problems that make a robot collapse or explode.

    python3 scripts/check_urdf.py urdf/n_s_my_robot.urdf.xacro
    python3 scripts/check_urdf.py old.urdf --quiet          # problems and totals only

Looks for:
  * joint axes that aren't along x, y or z (Blender-export leftovers: bending a knee also swings the leg sideways)
  * moving joints with effort 0 (no motor can hold them) or velocity 0 (the physics engine freezes them)
  * wheels that are revolute with limits (one turn and they stop) and joints locked at lower == upper
  * a root link with inertia (robot_state_publisher's KDL ignores it and warns)
  * inertias that no real body can have (ixx + iyy < izz, and so on) or that are tiny for the mass
Then prints the total mass, the centre of mass, and the torque each joint needs to hold the pose it spawns in.
Exit code 1 if anything was found.
"""
import argparse
import math
import subprocess
import sys
import xml.etree.ElementTree as ET

G = 9.81


def load(path):
    if path.endswith(".xacro"):
        out = subprocess.run(["xacro", path], capture_output=True, text=True)
        if out.returncode:
            sys.exit(out.stderr)
        return ET.fromstring(out.stdout)
    return ET.parse(path).getroot()


def vec(s, default="0 0 0"):
    return [float(v) for v in (s or default).split()]


def rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def apply(R, v):
    return [sum(R[i][k] * v[k] for k in range(3)) for i in range(3)]


def frame(el):
    o = el.find("origin") if el is not None else None
    return (rpy(*vec(o.get("rpy") if o is not None else None)), vec(o.get("xyz") if o is not None else None))


def compose(A, B):
    return mul(A[0], B[0]), [a + b for a, b in zip(apply(A[0], B[1]), A[1])]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("model", help="URDF or xacro")
    ap.add_argument("--quiet", action="store_true", help="problems and totals only")
    a = ap.parse_args()
    robot = load(a.model)
    links = {l.get("name"): l for l in robot.findall("link")}
    joints = robot.findall("joint")
    children = {j.find("child").get("link") for j in joints}
    root = next(n for n in links if n not in children)
    problems = []

    def problem(kind, what):
        problems.append((kind, what))

    # ---- joints
    for j in joints:
        name, kind = j.get("name"), j.get("type")
        if kind == "fixed":
            continue
        axis = vec(j.find("axis").get("xyz") if j.find("axis") is not None else None, "1 0 0")
        if sum(abs(v) > 1e-6 for v in axis) > 1:
            problem("diagonal axis", f"{name}: {' '.join(f'{v:.3f}' for v in axis)}")
        lim = j.find("limit")
        effort = float(lim.get("effort", 0)) if lim is not None else 0.0
        velocity = float(lim.get("velocity", 0)) if lim is not None else 0.0
        if effort == 0:
            problem("effort 0", name)
        if velocity == 0:
            problem("velocity 0 (frozen in Gazebo)", name)
        lo, hi = (float(lim.get("lower", 0)), float(lim.get("upper", 0))) if lim is not None else (0, 0)
        child = links.get(j.find("child").get("link"))
        cyl = child is not None and child.find("collision/geometry/cylinder") is not None
        if kind == "revolute" and lo == hi:
            problem("locked joint", f"{name}: lower = upper = {lo:g}")
        elif kind == "revolute" and cyl:
            problem("wheel as a revolute joint", f"{name}: {lo:g}..{hi:g} rad, one turn ({math.degrees(hi - lo):.0f}°) and it stops")

    # ---- inertia
    if links[root].find("inertial") is not None:
        problem("root link has inertia (KDL warning)", f"{root}: add a massless base_footprint above it")
    total, moment = 0.0, [0.0, 0.0, 0.0]
    frames, todo = {root: ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0, 0, 0])}, [root]
    by_parent = {}
    for j in joints:
        by_parent.setdefault(j.find("parent").get("link"), []).append(j)
    while todo:
        p = todo.pop()
        for j in by_parent.get(p, []):
            frames[j.find("child").get("link")] = compose(frames[p], frame(j))
            todo.append(j.find("child").get("link"))
    com_of = {}
    for name, l in links.items():
        inertial = l.find("inertial")
        if inertial is None:
            continue
        m = float(inertial.find("mass").get("value"))
        I = inertial.find("inertia")
        ixx, iyy, izz = (float(I.get(k, 0)) for k in ("ixx", "iyy", "izz"))
        if min(ixx + iyy - izz, iyy + izz - ixx, izz + ixx - iyy) < -1e-9 or min(ixx, iyy, izz) <= 0:
            problem("impossible inertia", f"{name}: ixx {ixx:g}, iyy {iyy:g}, izz {izz:g}")
        # a body of mass m has a radius of gyration sqrt(I/m); under 1 cm means a point mass: stiff, explodes
        gyr = math.sqrt(max(min(ixx, iyy, izz), 0) / m) if m > 0 else 0
        if m > 0 and gyr < 0.01:
            problem("tiny inertia for the mass", f"{name}: {m:g} kg spinning like a {gyr * 1000:.1f} mm ball")
        c = compose(frames[name], frame(inertial))[1]
        com_of[name] = (m, c)
        total += m
        moment = [mo + m * ci for mo, ci in zip(moment, c)]
    com = [mo / total for mo in moment] if total else [0, 0, 0]

    # ---- torque to hold the spawn pose: gravity on everything beyond the joint, about the joint axis
    subtree = {}

    def below(link):
        if link not in subtree:
            subtree[link] = [link] + [x for j in by_parent.get(link, []) for x in below(j.find("child").get("link"))]
        return subtree[link]

    holding = []
    for j in joints:
        if j.get("type") == "fixed":
            continue
        child = j.find("child").get("link")
        R, p = frames[child]
        axis = apply(R, vec(j.find("axis").get("xyz") if j.find("axis") is not None else None, "1 0 0"))
        tau = 0.0
        for l in below(child):
            if l in com_of:
                m, c = com_of[l]
                r = [ci - pi for ci, pi in zip(c, p)]
                f = [0, 0, -m * G]
                torque = [r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]]
                tau += sum(t * ax for t, ax in zip(torque, axis))
        lim = j.find("limit")
        effort = float(lim.get("effort", 0)) if lim is not None else 0.0
        holding.append((j.get("name"), abs(tau), effort))
        if abs(tau) > 0.5 and abs(tau) > effort:
            problem("too weak to hold the pose", f"{j.get('name')}: needs {abs(tau):.1f} N·m, effort {effort:g}")

    # ---- report
    kinds = {}
    for kind, what in problems:
        kinds.setdefault(kind, []).append(what)
    print(f"{a.model}: {len(links)} links, {len(joints)} joints, root {root}")
    print(f"mass {total:.1f} kg, centre of mass x {com[0]:+.3f} y {com[1]:+.3f} z {com[2]:+.3f} m from {root}")
    if not a.quiet:
        print("holding torque at the spawn pose (N·m needed / effort limit):")
        for name, tau, effort in sorted(holding, key=lambda h: -h[1]):
            if tau > 0.05:
                print(f"  {name:26s} {tau:6.1f} / {effort:g}")
    if not problems:
        print("no problems found")
        return 0
    print(f"{len(problems)} problems:")
    for kind, items in kinds.items():
        print(f"  {kind} ({len(items)})")
        for what in items if not a.quiet or len(items) <= 3 else items[:3] + [f"… {len(items) - 3} more"]:
            print(f"    {what}")
    return 1


if __name__ == "__main__":
    sys.exit(main())
