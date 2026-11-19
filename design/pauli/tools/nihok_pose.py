"""Nihok kinematics straight from the xacro (read-only), with the joint axes Pauli needs.

The xacro's joint axes are diagonal Blender-export leftovers. For this study the posed joints turn about clean axes:
  PITCH (body y): neck, head, hips, knees, ankles   -> head up, legs fold over the back
  YAW   (body x): shoulders, elbows, wrists          -> arms fold in the plane of the floor when lying prone
Right-arm joints take the mirrored (negative) angle.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
XACRO = os.path.normpath(os.path.join(HERE, "../../../src/nihok_description/urdf/n_s_my_robot.urdf.xacro"))

PITCH = {"n_neck_joint", "n_head_joint",
         "n_vleftsecondary_joint", "n_vleftprimary_joint", "n_vleftmisc_joint",
         "n_vrightsecondary_joint", "n_vrightprimary_joint", "n_vrightmisc_joint"}
YAW = {"n_hleftsecondary_joint", "n_hleftprimary_joint", "n_hleftmisc_joint",
       "n_hrightsecondary_joint", "n_hrightprimary_joint", "n_hrightmisc"}

PRONE_HEIGHT = 0.085          # chest centre above the floor when lying on the chest wheels (wheel x 0.06 + r 0.025)
SUPPORT = (-0.07, 0.06)       # wheel/castor contacts along the driving direction when prone


def rpy_m(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
                     [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
                     [-sp, cp*sr, cp*cr]])


def T(el):
    M = np.eye(4)
    if el is not None:
        M[:3, :3] = rpy_m(*[float(v) for v in el.get("rpy", "0 0 0").split()])
        M[:3, 3] = [float(v) for v in el.get("xyz", "0 0 0").split()]
    return M


def Rx(q):
    M = np.eye(4); c, s = math.cos(q), math.sin(q); M[:3, :3] = [[1, 0, 0], [0, c, -s], [0, s, c]]; return M


def Ry(q):
    M = np.eye(4); c, s = math.cos(q), math.sin(q); M[:3, :3] = [[c, 0, s], [0, 1, 0], [-s, 0, c]]; return M


def prone_world():
    """Whole robot pitched 90 deg forward: chest front (+x, the wheels) faces the floor, head points forward."""
    W = Ry(math.pi/2); W[2, 3] = PRONE_HEIGHT
    return W


def pose(neck=0, head=0, hip=0, knee=0, ankle=0, shoulder=0, elbow=0, wrist=0):
    """Joint angles in degrees -> {joint: radians}, legs and arms mirror-symmetric."""
    d = math.radians
    q = {"n_neck_joint": d(neck), "n_head_joint": d(head)}
    for side in ("left", "right"):
        q[f"n_v{side}secondary_joint"], q[f"n_v{side}primary_joint"], q[f"n_v{side}misc_joint"] = d(hip), d(knee), d(ankle)
    q["n_hleftsecondary_joint"], q["n_hleftprimary_joint"], q["n_hleftmisc_joint"] = d(shoulder), d(elbow), d(wrist)
    q["n_hrightsecondary_joint"], q["n_hrightprimary_joint"], q["n_hrightmisc"] = -d(shoulder), -d(elbow), -d(wrist)
    return q


class Robot:
    def __init__(self, path=XACRO):
        root = ET.fromstring(re.sub(r"<xacro:include[^>]*/>", "", open(path).read()))
        self.links = {l.get("name"): l for l in root.findall("link")}
        self.child_of = {j.find("child").get("link"): j for j in root.findall("joint")}
        self.base = next(n for n in self.links if n not in self.child_of)
        self.vis = {}
        for n, l in self.links.items():
            v = l.find("visual"); g = v.find("geometry")[0]
            self.vis[n] = (g.tag, g.attrib, T(v.find("origin")))
        self.inert = {n: (float(l.find("inertial/mass").get("value")), T(l.find("inertial/origin"))[:3, 3])
                      for n, l in self.links.items()}
        self.mass = sum(m for m, _ in self.inert.values())

    def fk(self, q=None, world=None):
        q = q or {}; world = np.eye(4) if world is None else world; out = {}

        def go(n):
            if n in out: return out[n]
            if n == self.base:
                M = world
            else:
                j = self.child_of[n]; name = j.get("name")
                M = go(j.find("parent").get("link")) @ T(j.find("origin"))
                a = q.get(name, 0.0)
                if a and name in PITCH: M = M @ Ry(a)
                elif a and name in YAW: M = M @ Rx(a)
            out[n] = M
            return M
        for n in self.links: go(n)
        return out

    def com(self, F):
        return sum(m*(F[n] @ np.r_[p, 1])[:3] for n, (m, p) in self.inert.items())/self.mass

    def faces(self, F):
        """Visual geometry as world-space polygons: [(polygon, link name)]."""
        out = []
        for n in self.links:
            tag, a, O = self.vis[n]
            if tag == "box": G = _box([float(v) for v in a["size"].split()])
            elif tag == "cylinder": G = _cyl(float(a["radius"]), float(a["length"]))
            else: G = _sph(float(a["radius"]))
            M = F[n] @ O
            out += [((M[:3, :3] @ f.T).T + M[:3, 3], n) for f in G]
        return out


def _box(s):
    x, y, z = [v/2 for v in s]
    P = np.array([[a*x, b*y, c*z] for a in (-1, 1) for b in (-1, 1) for c in (-1, 1)])
    return [P[f] for f in [[0, 1, 3, 2], [4, 5, 7, 6], [0, 1, 5, 4], [2, 3, 7, 6], [0, 2, 6, 4], [1, 3, 7, 5]]]


def _cyl(r, L, n=24):
    a = np.linspace(0, 2*np.pi, n, endpoint=False)
    t = np.c_[r*np.cos(a), r*np.sin(a), np.full(n, L/2)]; b = t.copy(); b[:, 2] *= -1
    return [t, b[::-1]] + [np.array([b[i], b[(i+1) % n], t[(i+1) % n], t[i]]) for i in range(n)]


def _sph(r, n=10):
    q = lambda t, p: [r*np.sin(t)*np.cos(p), r*np.sin(t)*np.sin(p), r*np.cos(t)]
    return [np.array([q(np.pi*i/n, np.pi*k/n), q(np.pi*i/n, np.pi*(k+1)/n), q(np.pi*(i+1)/n, np.pi*(k+1)/n),
                      q(np.pi*(i+1)/n, np.pi*k/n)]) for i in range(n) for k in range(2*n)]
