"""Search Pauli's leg tuck (hip, knee, ankle, mirrored) for a few head-up options.

Rules: CoM at least 3 cm inside the wheels, legs at least 2 cm off the floor, no leg passing through the chest or
itself, no leg part in front of the head. Ranked by holding torque (gravity, per leg) and height.
Works in the body x-z plane: prone, world forward = body z and world height = 0.085 - body x.

    python3 search_legs.py        # about 1 minute
"""
import functools
import math

import numpy as np

from nihok_pose import Robot, PRONE_HEIGHT, SUPPORT

R = Robot()
G = 9.81
HIP = np.array([0.0, -0.11])                                  # (body x, body z)
CHEST = None


def rot(p, a):
    return np.array([p[0]*math.cos(a) + p[1]*math.sin(a), -p[0]*math.sin(a) + p[1]*math.cos(a)])


def rect(c, a, hx, hz):
    return np.array([c + rot((sx*hx, sz*hz), a) for sx, sz in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def sat(P, Q):
    for poly in (P, Q):
        for i in range(4):
            e = poly[(i+1) % 4] - poly[i]; n = np.array([-e[1], e[0]])
            a, b = P @ n, Q @ n
            if a.max() <= b.min() + 1e-9 or b.max() <= a.min() + 1e-9: return False
    return True


CHEST = rect(np.zeros(2), 0, 0.05, 0.1125)


def leg(h, k, an, trim=0.045):
    a1, a2, a3 = h, h+k, h+k+an
    knee = HIP + rot((0, -0.23), a1); ankle = knee + rot((0, -0.24), a2)
    c = [HIP + rot((0, -0.12), a1), knee + rot((0, -0.12), a2), ankle + rot((0, -0.07), a3)]
    full = [rect(c[0], a1, .025, .1125), rect(c[1], a2, .025, .1125), rect(c[2], a3, .025, .0625)]
    # joints sit on the centre line, so neighbours always touch at their shared end: test them without it
    thigh_far = rect(HIP + rot((0, -0.12 - trim/2), a1), a1, .025, .1125 - trim/2)
    thigh_near = rect(HIP + rot((0, -0.12 + trim/2), a1), a1, .025, .1125 - trim/2)
    shin_near = rect(knee + rot((0, -0.12 + trim/2), a2), a2, .025, .1125 - trim/2)
    return full, thigh_far, thigh_near, shin_near, c, knee, ankle


@functools.lru_cache(None)
def upper_body(neck, head):
    """Mass, mass-moment (body x, z) and corner points of everything except the legs, for one head pose."""
    F = R.fk({"n_neck_joint": neck, "n_head_joint": head})
    m, acc, pts = 0.0, np.zeros(2), []
    for n, (mm, p) in R.inert.items():
        if n.startswith("n_v"): continue
        w = (F[n] @ np.r_[p, 1])[:3]; m += mm; acc += mm*np.array([w[0], w[2]])
    for f, n in R.faces(F):
        if not n.startswith("n_v"): pts.append(f)
    return m, acc, np.vstack(pts)


def evaluate(h, k, an, neck, head):
    full, thigh_far, thigh_near, shin_near, c, knee, ankle = leg(h, k, an)
    pts = np.vstack(full)
    if pts[:, 0].max() > PRONE_HEIGHT - 0.02: return None                       # 2 cm off the floor
    if sat(full[2], CHEST) or sat(full[1], CHEST) or sat(thigh_far, CHEST): return None
    if sat(full[2], thigh_near) or sat(shin_near, thigh_near) or sat(full[2], full[0]): return None
    if pts[:, 1].max() > 0.08: return None                                     # stays behind the head
    mu, au, up = upper_body(neck, head)
    com = (au + 2*(8*c[0] + 4*c[1] + 2*c[2]))/(mu + 28)
    cx = com[1]
    margin = min(cx - SUPPORT[0], SUPPORT[1] - cx)
    if margin < 0.03: return None
    # holding torque about each pitch joint = weight x horizontal lever (body z)
    t_hip = G*abs(8*(c[0][1]-HIP[1]) + 4*(c[1][1]-HIP[1]) + 2*(c[2][1]-HIP[1]))
    t_knee = G*abs(4*(c[1][1]-knee[1]) + 2*(c[2][1]-knee[1])); t_ankle = G*abs(2*(c[2][1]-ankle[1]))
    zs = np.r_[up[:, 2], pts[:, 1]]; xs = np.r_[up[:, 0], pts[:, 0]]
    return dict(hip=h, knee=k, ankle=an, neck=neck, head=head, com_h=PRONE_HEIGHT - com[0], margin=margin,
                length=zs.max() - zs.min(), height=PRONE_HEIGHT - xs.min(),
                t_hip=t_hip, t_knee=t_knee, t_ankle=t_ankle, effort=t_hip + t_knee + t_ankle)


if __name__ == "__main__":
    d, deg = math.radians, lambda v: round(math.degrees(v))
    res = []
    for nk, hd in [(-90, 0), (-45, -45)]:
        for h in range(-20, 181, 5):
            for k in range(-170, 171, 5):
                for an in range(-150, 151, 5):
                    r = evaluate(d(h), d(k), d(an), d(nk), d(hd))
                    if r: res.append(r)
    print(f"{len(res)} poses pass the rules")
    line = lambda p: (f"neck {deg(p['neck'])} head {deg(p['head'])} | hip {deg(p['hip'])} knee {deg(p['knee'])} "
                      f"ankle {deg(p['ankle'])} | torque/leg {p['effort']:.1f} N·m (knee {p['t_knee']:.1f}) | "
                      f"length {p['length']:.2f} height {p['height']:.2f} CoM {p['com_h']*100:.1f} cm high, "
                      f"{p['margin']*100:.1f} cm inside")
    print("lowest:"); [print(" ", line(p)) for p in sorted(res, key=lambda p: (round(p["height"], 3), p["effort"]))[:3]]
    print("trade-off, height vs holding torque (neck -90):")
    best, front = 1e9, {}
    for p in res:
        if deg(p["neck"]) != -90: continue
        b = round(p["height"], 2)
        if b not in front or p["effort"] < front[b]["effort"]: front[b] = p
    for b in sorted(front):
        if front[b]["effort"] < best:
            best = front[b]["effort"]; print(f"  height <= {b:.2f} m: ", line(front[b]))
