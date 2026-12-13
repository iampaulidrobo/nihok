#!/usr/bin/env python3
"""Fit Nihok, a suit you wear, around a wearer of a given height.

    python3 scripts/fit_to_wearer.py                        # 6 ft wearer: urdf/my_robot.urdf -> urdf/my_robot_6ft.urdf
    python3 scripts/fit_to_wearer.py --wearer-mass 0        # the empty suit
    python3 scripts/fit_to_wearer.py --height 1.75 --wearer-mass 70 --out urdf/my_robot_175.urdf
    python3 scripts/urdf2xacro.py urdf/my_robot_6ft.urdf --out urdf/n_s_my_robot.urdf.xacro   # then the xacro

Nihok is worn: every joint of the suit sits on the wearer's joint, and every link is a shell around
the wearer's body part. The Blender model was 0.95 m tall, every limb about half of a 6 ft person;
this keeps every link, joint, axis, limit and material from that export and sets the sizes, joint
positions, masses and inertias.

Where the numbers come from (H = the wearer's height):
  * joint centres: Drillis & Contini fractions of H (Winter, "Biomechanics and Motor Control of Human
    Movement"): ankle 0.039H, knee 0.285H, hip 0.530H, shoulder 0.800H, top of the shoulders 0.818H,
    chin 0.870H; upper arm 0.186H, forearm 0.146H, hand 0.108H, foot 0.152H long
  * the wearer's body parts (BODY, for 1.83 m, scaled with H): rounded adult male widths and depths
  * the shell: body part + CLEARANCE (padding gap) + WALL on every side; a SOLE under each foot,
    a helmet over the head, and a BACKPACK behind the chest for the battery and computer
  * the suit's mass: shell area x SHELL_KG_M2 (composite, liner, straps) + the actuator at the
    joint that moves the link (ACTUATOR) + battery and computer in the chest + wheels and castor
  * the wearer's mass: Dempster fractions of --wearer-mass, a solid box the size of the body part,
    added to the link it's strapped into (0 = the empty suit)
  * inertias: suit as a solid box of the shell, wearer as a solid box of the body part, combined
    about their joint centre of mass

Frames follow the export: the chest is the root, at the wearer's torso centre; each limb hangs from a
joint on the face of its parent and its shell is centred half a length further on (arms along +-y in a
T-pose, legs along -z, head +z). The chest wheels sit on the chest front (+x): lying face down, the
suit rolls on them with the wearer inside.
"""
import argparse
import os
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
URDF = os.path.join(HERE, "..", "urdf")

CLEARANCE = 0.01      # m, padding between the body and the shell, each side
WALL = 0.02           # m, shell thickness
SOLE = 0.04           # m, under each foot
HELMET_TOP = 0.03     # m, above the head
BACKPACK = 0.10       # m, battery and computer behind the torso
SHELL_KG_M2 = 6.0     # kg per m2 of shell: composite, foam liner, straps, wiring
BATTERY_KG = 8.0      # 48 V ~1 kWh pack, computer, wiring, in the chest/backpack
# actuator at the joint that moves each link (motor + gearbox + driver), kg
ACTUATOR = {"thigh": 3.0, "shank": 2.5, "foot": 1.5, "upper_arm": 2.0, "forearm": 1.2, "hand": 0.5,
            "neck": 0.6, "head": 0.3}
# the wearer's body parts at 1.83 m (x = front-back depth, then the other size across the limb), m
BODY = {"torso": (0.25, 0.36), "neck": (0.13, 0.13), "head": (0.20, 0.16),
        "upper_arm": (0.11, 0.11), "forearm": (0.09, 0.09), "hand": (0.09, 0.04),
        "thigh": (0.17, 0.13), "shank": (0.12, 0.11), "foot": (0.10,)}
# Dempster segment mass fractions
DEMPSTER = {"torso": 0.497, "neck": 0.017, "head": 0.064, "upper_arm": 0.028, "forearm": 0.016,
            "hand": 0.006, "thigh": 0.100, "shank": 0.0465, "foot": 0.0145}


def layout(H):
    """{link: dict(seg, outer size/centre, inner size/centre)}, {child link: joint xyz}, torso height above the floor."""
    k = H / 1.83
    pad = CLEARANCE + WALL
    ankle, knee, hip = 0.039 * H, 0.285 * H, 0.530 * H
    chest_top, shoulder, chin = 0.818 * H, 0.800 * H, 0.870 * H
    upper, fore, hand = 0.186 * H, 0.146 * H, 0.108 * H
    thigh, shank = hip - knee, knee - ankle
    neck_h, head_h, foot_l = chin - chest_top, H - chin, 0.152 * H
    torso_h = chest_top - hip
    torso_c = (hip + chest_top) / 2
    chest_z = SOLE + torso_c                       # torso centre above the floor, standing in the suit
    b = {n: tuple(v * k for v in s) for n, s in BODY.items()}

    L, J = {}, {}

    def link(name, seg, inner, ic, outer=None, oc=None):
        outer = outer or tuple(s + 2 * pad for s in inner)
        L[name] = dict(seg=seg, outer=outer, oc=oc or ic, inner=inner, ic=ic)

    td, tw = b["torso"]
    link("n_chest_link", "torso", (td, tw, torso_h), (0, 0, 0),
         (td + 2 * pad + BACKPACK, tw + 2 * pad, torso_h + 2 * WALL), (-BACKPACK / 2, 0, 0))
    chest_front = td / 2 + pad
    nd, nw = b["neck"]
    link("n_neck_link", "neck", (nd, nw, neck_h), (0, 0, neck_h / 2), (nd + 2 * pad, nw + 2 * pad, neck_h))
    hd, hw = b["head"]
    link("n_head_link", "head", (hd, hw, head_h), (0, 0, head_h / 2),
         (hd + 2 * pad, hw + 2 * pad, head_h + HELMET_TOP), (0, 0, (head_h + HELMET_TOP) / 2))
    J["n_neck_link"] = (0, 0, torso_h / 2)
    J["n_head_link"] = (0, 0, neck_h)

    r, w, rc = 0.08 * k, 0.04 * k, 0.04 * k        # chest wheels and castor
    for side, s in (("left", 1), ("right", -1)):
        # arms in a T-pose along +-y: secondary = upper arm, primary = forearm, misc = hand (palm down)
        for part, seg, length in (("secondary", "upper_arm", upper), ("primary", "forearm", fore), ("misc", "hand", hand)):
            d, t = b[seg]
            outer_len = length + (pad if seg == "hand" else 0)                  # a cap over the fingertips
            link(f"n_h{side}{part}_link", seg, (d, length, t), (0, s * length / 2, 0),
                 (d + 2 * pad, outer_len, t + 2 * pad), (0, s * outer_len / 2, 0))
        J[f"n_h{side}secondary_link"] = (0, s * tw / 2, shoulder - torso_c)
        J[f"n_h{side}primary_link"] = (0, s * upper, 0)
        J[f"n_h{side}misc_link"] = (0, s * fore, 0)
        # legs along -z: secondary = thigh, primary = shank, misc = foot (heel 7 cm behind the ankle)
        for part, seg, length in (("secondary", "thigh", thigh), ("primary", "shank", shank)):
            d, wd = b[seg]
            link(f"n_v{side}{part}_link", seg, (d, wd, length), (0, 0, -length / 2),
                 (d + 2 * pad, wd + 2 * pad, length), (0, 0, -length / 2))
        fw = b["foot"][0]; fcx = foot_l / 2 - 0.07 * k
        link(f"n_v{side}misc_link", "foot", (foot_l, fw, ankle), (fcx, 0, -ankle / 2),
             (foot_l + 2 * pad, fw + 2 * pad, ankle + SOLE), (fcx, 0, -(ankle + SOLE) / 2))
        J[f"n_v{side}secondary_link"] = (0, s * (b["thigh"][1] / 2 + pad + 0.005), -torso_h / 2)   # thigh shells 1 cm apart
        J[f"n_v{side}primary_link"] = (0, 0, -thigh)
        J[f"n_v{side}misc_link"] = (0, 0, -shank)
        # chest wheels on the front of the shell: primitive = upper pair, secondary = lower pair
        for name, z in (("primitive", 0.53), ("secondary", -0.62)):
            L[f"n_{side}{name}_link"] = dict(seg=None, outer=(r, w), oc=(0, 0, 0), kind="cylinder", mass=1.5 * k ** 3)
            J[f"n_{side}{name}_link"] = (chest_front + 0.01 * k, s * 0.7 * tw / 2, z * torso_h / 2)
    L["n_castor_link"] = dict(seg=None, outer=(rc,), oc=(0, 0, 0), kind="sphere", mass=0.5 * k ** 3)
    J["n_castor_link"] = (chest_front + 0.01 * k + r - rc, 0, 0.53 * torso_h / 2)
    tall = chest_z + torso_h / 2 + neck_h + head_h + HELMET_TOP
    return L, J, chest_z, tall


def box_inertia(m, size):
    x, y, z = size
    return [m * (y * y + z * z) / 12, m * (x * x + z * z) / 12, m * (x * x + y * y) / 12]


def masses(L, wearer_mass):
    """Each link: suit mass, wearer mass, their combined centre and inertia (diagonal, about that centre)."""
    for d in L.values():
        if d["seg"] is None:                       # wheels and castor: solid, nobody inside
            m = d["mass"]
            if d["kind"] == "cylinder":
                rr, h = d["outer"]; side = m * (3 * rr * rr + h * h) / 12
                I = [side, m * rr * rr / 2, side]  # axis along y once the visual's rpy (pi/2, 0, 0) is applied
            else:
                I = [0.4 * m * d["outer"][0] ** 2] * 3
            d.update(suit=m, wearer=0.0, com=d["oc"], I=I)
            continue
        x, y, z = d["outer"]
        suit = SHELL_KG_M2 * 2 * (x * y + y * z + x * z) + ACTUATOR.get(d["seg"], 0) + (BATTERY_KG if d["seg"] == "torso" else 0)
        wear = DEMPSTER[d["seg"]] * wearer_mass
        m = suit + wear
        com = [(suit * a + wear * c) / m for a, c in zip(d["oc"], d["ic"])]
        I = [0.0, 0.0, 0.0]
        for mm, size, c in ((suit, d["outer"], d["oc"]), (wear, d["inner"], d["ic"])):
            Ib = box_inertia(mm, size); dx, dy, dz = (c[i] - com[i] for i in range(3))
            I = [I[0] + Ib[0] + mm * (dy * dy + dz * dz), I[1] + Ib[1] + mm * (dx * dx + dz * dz),
                 I[2] + Ib[2] + mm * (dx * dx + dy * dy)]
        d.update(suit=suit, wearer=wear, mass=m, com=com, I=I, kind="box")


def f(*v):
    return " ".join(f"{x:.5f}" for x in v).replace("-0.00000", "0.00000")


def set_geometry(el, d):
    geo = el.find("geometry")
    for g in list(geo):
        geo.remove(g)
    if d["kind"] == "box":
        ET.SubElement(geo, "box", size=f(*d["outer"]))
    elif d["kind"] == "cylinder":
        ET.SubElement(geo, "cylinder", radius=f(d["outer"][0]), length=f(d["outer"][1]))
    else:
        ET.SubElement(geo, "sphere", radius=f(d["outer"][0]))
    org = el.find("origin")
    if org is None:
        org = ET.SubElement(el, "origin")
    org.set("xyz", f(*d["oc"]))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("urdf", nargs="?", default=os.path.join(URDF, "my_robot.urdf"), help="Blender export (default: urdf/my_robot.urdf)")
    p.add_argument("--height", type=float, default=1.83, help="the wearer's height in metres (default 1.83 = 6 ft)")
    p.add_argument("--wearer-mass", type=float, default=75.0, help="the wearer's mass in kg, 0 for the empty suit (default 75)")
    p.add_argument("--out", default=os.path.join(URDF, "my_robot_6ft.urdf"))
    a = p.parse_args()

    tree = ET.parse(a.urdf); robot = tree.getroot()
    L, J, chest_z, tall = layout(a.height)
    masses(L, a.wearer_mass)
    names = {l.get("name") for l in robot.findall("link")}
    if missing := sorted(set(L) ^ names):
        raise SystemExit(f"links don't match the layout: {missing}")

    for link in robot.findall("link"):
        d = L[link.get("name")]
        for tag in ("visual", "collision"):        # collision = visual (the export had neck/head collisions swapped)
            for el in link.findall(tag):
                set_geometry(el, d)
        inl = link.find("inertial")
        inl.find("origin").set("xyz", f(*d["com"]))
        inl.find("mass").set("value", f(d["mass"]))
        inl.find("inertia").attrib.update(ixx=f(d["I"][0]), iyy=f(d["I"][1]), izz=f(d["I"][2]), ixy=f(0), ixz=f(0), iyz=f(0))
    for joint in robot.findall("joint"):
        joint.find("origin").set("xyz", f(*J[joint.find("child").get("link")]))

    suit = sum(d["suit"] for d in L.values()); wearer = sum(d["wearer"] for d in L.values())
    robot.insert(0, ET.Comment(f" Nihok, a suit fitted to a {a.height:.2f} m wearer: {tall:.2f} m tall, suit {suit:.1f} kg, "
                                f"wearer {wearer:.1f} kg inside. Generated by scripts/fit_to_wearer.py from "
                                f"{os.path.basename(a.urdf)}; don't edit by hand. "))
    ET.indent(tree, "  ")
    tree.write(a.out, encoding="unicode", xml_declaration=False)
    with open(a.out, "r+") as fh:
        s = fh.read(); fh.seek(0); fh.write('<?xml version="1.0" encoding="utf-8"?>\n' + s + "\n")

    print(f"wrote {os.path.relpath(a.out)}: a suit for a {a.height:.2f} m wearer, {tall:.2f} m tall outside")
    print(f"  mass: suit {suit:.1f} kg + wearer {wearer:.1f} kg = {suit + wearer:.1f} kg")
    print(f"  torso centre {chest_z:.3f} m above the floor standing (Gazebo: z:={chest_z + 0.01:.2f})")
    for n in ("n_chest_link", "n_neck_link", "n_head_link", "n_hleftsecondary_link", "n_hleftprimary_link", "n_hleftmisc_link",
              "n_vleftsecondary_link", "n_vleftprimary_link", "n_vleftmisc_link"):
        d = L[n]
        print(f"  {n:24s} shell {' x '.join(f'{v:.2f}' for v in d['outer']):20s} m   suit {d['suit']:5.1f} kg   wearer {d['wearer']:5.1f} kg")


if __name__ == "__main__":
    main()
