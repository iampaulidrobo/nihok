#!/usr/bin/env python3
"""Draw Nihok as a suit with the wearer inside, front and side, to design/nihok_suit_6ft.png.

    python3 design/draw_suit.py [--height 1.83] [--out design/nihok_suit_6ft.png]

Uses the same layout as src/nihok_description/scripts/fit_to_wearer.py, so it always matches the URDF.
"""
import argparse, os, sys
HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.join(HERE, "..", "src", "nihok_description")
sys.path.insert(0, os.path.join(PKG, "scripts")); sys.dont_write_bytecode = True
import xml.etree.ElementTree as ET
import numpy as np, matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Circle
import fit_to_wearer as F

p = argparse.ArgumentParser(); p.add_argument("--height", type=float, default=1.83)
p.add_argument("--wearer-mass", type=float, default=75.0)
p.add_argument("--out", default=os.path.join(HERE, "nihok_suit_6ft.png")); a = p.parse_args()
L, J, chest_z, tall = F.layout(a.height); F.masses(L, a.wearer_mass)
r = ET.parse(os.path.join(PKG, "urdf", "my_robot.urdf")).getroot()
parent = {j.find("child").get("link"): j.find("parent").get("link") for j in r.findall("joint")}


def pos(n):
    q = np.array([0, 0, chest_z])
    while n in parent:
        q = q + np.array(J[n]); n = parent[n]
    return q


col = {"torso": "#9aa3ad", "neck": "#b9c0c8", "head": "#e0a030", "upper_arm": "#3fae5a", "forearm": "#3fae5a", "hand": "#3fae5a"}
fig, axs = plt.subplots(1, 2, figsize=(12, 7.6), dpi=130, gridspec_kw=dict(width_ratios=[2.2, 1]))
for ax, (i, j, title) in zip(axs, [(1, 2, "Front"), (0, 2, "Side (front is to the right)")]):
    for n in sorted(L, key=lambda n: -pos(n)[0] if i == 1 else pos(n)[1]):
        d = L[n]; q = pos(n)
        if d["seg"] is None:                        # wheels and castor
            c = q + np.array(d["oc"]); rr = d["outer"][0]
            if d["kind"] == "cylinder" and i == 1:
                ax.add_patch(Rectangle((c[1] - d["outer"][1] / 2, c[2] - rr), d["outer"][1], 2 * rr, fc="#2f5fd0", ec="#123", lw=.5, zorder=3))
            else:
                ax.add_patch(Circle((c[i], c[j]), rr, fc="#2f5fd0", ec="#123", lw=.5, zorder=3))
            continue
        c = q + np.array(d["oc"]); s = d["outer"]   # the suit's shell
        ax.add_patch(Rectangle((c[i] - s[i] / 2, c[j] - s[j] / 2), s[i], s[j], fc=col.get(d["seg"], "#7d8794"), alpha=.30, ec="#333", lw=1, zorder=1))
        c = q + np.array(d["ic"]); s = d["inner"]   # the wearer's body part
        ax.add_patch(Rectangle((c[i] - s[i] / 2, c[j] - s[j] / 2), s[i], s[j], fc="#e8b48f", ec="#a0704f", lw=.6, zorder=2))
    ax.axhline(0, color="#555", lw=1.5)
    ax.axhline(a.height + F.SOLE, color="#d33", ls=":", lw=1); ax.axhline(tall, color="#555", ls="--", lw=.8)
    ax.set_aspect("equal"); ax.set_ylim(-0.05, 2.02); ax.set_title(title, fontsize=11)
    ax.set_yticks(np.arange(0, 2.01, 0.25)); ax.grid(alpha=.25)
axs[0].set_xlim(-1.1, 1.1); axs[1].set_xlim(-0.45, 0.45); axs[0].set_ylabel("height (m)")
axs[0].text(1.08, tall + .02, f"suit {tall:.2f} m", ha="right", fontsize=9)
axs[0].text(-1.08, a.height + F.SOLE - .06, f"top of your head: {a.height:.2f} m + {F.SOLE * 100:.0f} cm sole", color="#d33", fontsize=9)
suit = sum(d["suit"] for d in L.values())
fig.suptitle(f"Nihok as a suit for a {a.height:.2f} m wearer: shells (grey/green/orange) around you (skin)  ·  "
             f"suit {suit:.0f} kg + you {a.wearer_mass:.0f} kg", fontsize=12)
fig.tight_layout(); fig.savefig(a.out); print("wrote", os.path.relpath(a.out))
