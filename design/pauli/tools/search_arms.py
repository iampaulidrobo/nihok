"""Search Pauli's arm fold (shoulder, elbow, wrist, mirrored) on top of the leg tuck.

Prone, the arm joints turn about the vertical axis, so the arms stay at mid-chest height in the body y-z plane
(y = left, z = forward) and gravity costs them nothing. Rules: no collisions (5 mm gap) with the chest, neck,
thighs, the other arm or the arm itself; CoM at least 3 cm inside the wheels. Ranked by footprint.

    python3 search_arms.py            # arms may reach forward under the head (about 1.5 minutes)
    python3 search_arms.py --behind   # arms must stay behind the head's face
"""
import math
import sys

import numpy as np

from nihok_pose import Robot, pose, prone_world, SUPPORT

GAP = 0.005


def rect(c, a, hl, ht):
    u = np.array([math.cos(a), math.sin(a)]); v = np.array([-math.sin(a), math.cos(a)])
    return np.array([c + su*hl*u + sv*ht*v for su, sv in ((-1, -1), (1, -1), (1, 1), (-1, 1))])


def aabb(y0, y1, z0, z1):
    return np.array([[y0, z0], [y1, z0], [y1, z1], [y0, z1]])


def sat(P, Q):
    for poly in (P, Q):
        for i in range(4):
            e = poly[(i+1) % 4] - poly[i]; n = np.array([-e[1], e[0]])
            a, b = P @ n, Q @ n
            if a.max() <= b.min() + 1e-9 or b.max() <= a.min() + 1e-9: return False
    return True


CHEST = aabb(-0.10, 0.10, -0.1125, 0.1125)
NECK = aabb(-0.025, 0.025, 0.085, 0.135)                                   # neck stands up from the chest top
THIGHS = [aabb(0.035, 0.065, -0.17, -0.10), aabb(-0.065, -0.035, -0.17, -0.10)]   # where they leave the hips


def arm(s, e, w, side=1, trim=0.03):
    S = np.array([side*0.10, 0.05])
    d = lambda a: np.array([math.cos(a), math.sin(a)])
    if side > 0: a1, a2, a3 = s, s+e, s+e+w
    else: a1 = math.pi - s; a2 = a1 - e; a3 = a2 - w                          # mirror image of the left arm
    E = S + 0.12*d(a1); W = E + 0.14*d(a2)
    c = [S + 0.06*d(a1), E + 0.07*d(a2), W + 0.04*d(a3)]
    full = [rect(c[0], a1, .0625+GAP, .025+GAP), rect(c[1], a2, .0625+GAP, .025+GAP), rect(c[2], a3, .0375+GAP, .025+GAP)]
    up_far = rect(S + (0.06 + trim/2)*d(a1), a1, .0625 - trim/2, .025)
    fo_near = rect(E + (0.07 - trim/2)*d(a2), a2, .0625 - trim/2, .025)
    fo_far = rect(E + (0.07 + trim/2)*d(a2), a2, .0625 - trim/2, .025)
    hand_far = rect(W + (0.04 + trim/2)*d(a3), a3, .0375 - trim/2, .025)
    return full, up_far, fo_near, fo_far, hand_far, c


# everything but the arms, in the leg-tuck pose (from the kinematics, not hand-typed)
_R = Robot()
_F = _R.fk(pose(neck=-90, hip=65, knee=115, ankle=90), prone_world())
_REST = [(m, (_F[n] @ np.r_[p, 1])[0]) for n, (m, p) in _R.inert.items() if not n.startswith(("n_hleft", "n_hright"))]
M_REST = sum(m for m, _ in _REST); X_REST = sum(m*x for m, x in _REST)
_pts = np.vstack([f for f, n in _R.faces(_F) if not n.startswith(("n_hleft", "n_hright"))])
BACK, FRONT = _pts[:, 0].min(), _pts[:, 0].max()


def evaluate(s, e, w, front_limit):
    fl, up_far, fo_near, fo_far, hand_far, c = arm(s, e, w, 1)
    fr = arm(s, e, w, -1)[0]
    if sat(up_far, CHEST) or sat(fl[1], CHEST) or sat(fl[2], CHEST): return None
    if any(sat(p, NECK) for p in fl) or any(sat(p, t) for p in fl for t in THIGHS): return None
    if sat(fl[2], fl[0]) or sat(fo_far, up_far) or sat(hand_far, fo_near): return None
    if any(sat(p, q) for p in fl for q in fr): return None
    pts = np.vstack(fl)
    if pts[:, 1].max() > front_limit: return None
    cx = (X_REST + 2*(4*c[0][1] + 2*c[1][1] + 1*c[2][1]))/(M_REST + 14)
    margin = min(cx - SUPPORT[0], SUPPORT[1] - cx)
    if margin < 0.03: return None
    width = max(0.20, 2*np.abs(pts[:, 0]).max())
    length = max(FRONT, pts[:, 1].max()) - min(BACK, pts[:, 1].min())
    return dict(s=s, e=e, w=w, width=width, length=length, area=width*length, margin=margin)


if __name__ == "__main__":
    behind = "--behind" in sys.argv
    limit = FRONT - 0.01 if behind else FRONT + 0.20
    r, res = math.radians, []
    for s in range(-180, 180, 5):
        for e in range(-175, 176, 5):
            for w in range(-175, 176, 5):
                x = evaluate(r(s), r(e), r(w), limit)
                if x: x.update(sd=s, ed=e, wd=w); res.append(x)
    print(f"{len(res)} arm folds pass the rules ({'behind the head' if behind else 'may reach under the head'})")
    for m in (0.03, 0.04, 0.05, 0.06):
        p = min((p for p in res if p["margin"] >= m), key=lambda p: (round(p["area"], 3), p["length"]), default=None)
        if p: print(f"  CoM >= {m*100:.0f} cm inside: shoulder {p['sd']} elbow {p['ed']} wrist {p['wd']} | "
                    f"{p['length']:.2f} x {p['width']:.2f} m, {p['margin']*100:.1f} cm inside")
