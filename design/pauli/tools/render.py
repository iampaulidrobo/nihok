"""Draw the Pauli study images into ../images: each row is one pose with a 3D view, a side view and a top view.

    python3 render.py
"""
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

from nihok_pose import Robot, pose, prone_world, SUPPORT

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "images")
R = Robot()


def colour(n):
    k = n[2:].replace("_link", "")
    if k in ("chest", "neck"): return {"chest": "#9aa3ad", "neck": "#b9c0c8"}[k]
    if k == "head": return "#e0a030"
    if k == "castor": return "#333333"
    if "primitive" in k or k in ("leftsecondary", "rightsecondary"): return "#2f5fd0"   # chest wheels
    return "#3fae5a" if k.startswith("h") else "#7d8794"                                # arms green, legs grey


def shade(fs):
    L = np.array([0.4, -0.5, 0.75]); L /= np.linalg.norm(L); out = []
    for f, n in fs:
        nr = np.cross(f[1]-f[0], f[2]-f[0]); m = np.linalg.norm(nr)
        k = 0.55 + 0.45*abs(nr @ L)/m if m > 1e-12 else 0.8
        out.append(np.clip(np.array(matplotlib.colors.to_rgb(colour(n)))*k, 0, 1))
    return out


def row(fig, gs, i, title, q, world, support, standing=False):
    F = R.fk(q, world); fs = R.faces(F); sh = shade(fs); c = R.com(F)
    P = np.vstack([f for f, _ in fs]); lo, hi = P.min(0), P.max(0)
    xl, zl = ((-0.45, 0.45), (0, 1.0)) if standing else ((-0.75, 0.3), (0, 0.4))

    ax = fig.add_subplot(gs[i, 0], projection="3d")
    ax.add_collection3d(Poly3DCollection([f for f, _ in fs], facecolors=sh, edgecolors=(0, 0, 0, .22), linewidths=.3))
    ax.scatter(*c, color="red", s=30, depthshade=False)
    span = xl[1]-xl[0]
    ax.set_xlim(*xl); ax.set_ylim(-span/2, span/2); ax.set_zlim(*zl)
    ax.set_box_aspect((1, 1, (zl[1]-zl[0])/span)); ax.view_init(elev=24, azim=-60)
    ax.set_title(title, fontsize=12, fontweight="bold", loc="left")

    side = fig.add_subplot(gs[i, 1])
    for k in sorted(range(len(fs)), key=lambda k: -fs[k][0][:, 1].mean()):
        side.fill(fs[k][0][:, 0], fs[k][0][:, 2], color=sh[k], ec=(0, 0, 0, .3), lw=.4)
    side.axhline(0, color="#8a7f62", lw=2)
    side.plot(list(support), [-0.012]*2, color="#1a9a3a", lw=5, solid_capstyle="butt")
    side.plot(c[0], c[2], "o", color="red", ms=6); side.axvline(c[0], color="red", lw=.8, ls=":")
    side.set_aspect("equal"); side.set_xlim(*xl); side.set_ylim(-0.04, zl[1]); side.grid(alpha=.25)
    side.set_xlabel("x (m), forward →"); side.set_ylabel("height (m)"); side.set_title("Side", fontsize=10)
    ok = support[0] <= c[0] <= support[1]
    margin = min(c[0]-support[0], support[1]-c[0])
    side.text(0.01, 0.98, f"length {hi[0]-lo[0]:.2f} m · width {hi[1]-lo[1]:.2f} m · height {hi[2]:.2f} m\n"
                          f"CoM {c[2]*100:.1f} cm high, {'inside' if ok else 'OUTSIDE'} the support "
                          f"({margin*100:+.1f} cm)", transform=side.transAxes, va="top", fontsize=9,
              family="monospace", color="#1a5a2a" if ok else "#a01010")

    top = fig.add_subplot(gs[i, 2])
    for k in sorted(range(len(fs)), key=lambda k: fs[k][0][:, 2].mean()):
        top.fill(fs[k][0][:, 0], fs[k][0][:, 1], color=sh[k], ec=(0, 0, 0, .3), lw=.4)
    top.plot(c[0], c[1], "o", color="red", ms=6)
    top.add_patch(Rectangle((support[0], -0.075), support[1]-support[0], 0.15, fill=False, ec="#1a9a3a", lw=1.5, ls="--"))
    top.set_aspect("equal"); top.set_xlim(*xl); top.set_ylim(-0.48, 0.48); top.grid(alpha=.25)
    top.set_xlabel("x (m), forward →"); top.set_ylabel("y (m)"); top.set_title("Top", fontsize=10)
    return dict(length=hi[0]-lo[0], width=hi[1]-lo[1], height=hi[2], com_h=c[2], margin=margin)


def figure(name, rows):
    fig = plt.figure(figsize=(20, 4.8*len(rows)), dpi=100)
    gs = fig.add_gridspec(len(rows), 3, width_ratios=[1, 1.15, 1.15])
    stats = {r[0]: row(fig, gs, i, *r) for i, r in enumerate(rows)}
    fig.tight_layout(); fig.savefig(os.path.join(OUT, name)); plt.close(fig)
    for k, v in stats.items():
        print(f"{name:28s} {k:52s} " + " ".join(f"{a} {b:.3f}" for a, b in v.items()))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    STAND = np.eye(4); STAND[2, 3] = 0.7125            # feet on the floor
    FEET = (-0.025, 0.025)
    PRONE = prone_world()
    TUCK = dict(neck=-90, hip=65, knee=115, ankle=90)
    P1 = dict(TUCK, shoulder=20, elbow=-110, wrist=-110)
    P2 = dict(TUCK, shoulder=45, elbow=100, wrist=95)

    figure("01_nihok_to_pauli.png", [
        ("Nihok (standing, today)", pose(), STAND, FEET, True),
        ("Pauli (head up, legs tucked, hands folded)", pose(**P1), PRONE, SUPPORT)])
    figure("02_prone_straight.png", [
        ("Prone, nothing moved", pose(), PRONE, SUPPORT)])
    figure("03_head_up_legs_tucked.png", [
        ("Seal: head up, shins up (tips back)", pose(neck=-45, head=-45, knee=90), PRONE, SUPPORT),
        ("Pick: head up, legs tucked", pose(**TUCK), PRONE, SUPPORT)])
    figure("04_arms_folded.png", [
        ("Arms out", pose(**TUCK), PRONE, SUPPORT),
        ("P1 hands folded at the sides (pick)", pose(**P1), PRONE, SUPPORT),
        ("P2 sphinx paws forward", pose(**P2), PRONE, SUPPORT)])
