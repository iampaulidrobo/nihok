#!/usr/bin/env python3
"""Turn an OpenStreetMap export (.osm) into a Gazebo world: buildings, roads, pitches and the ground.

    python3 scripts/osm_to_world.py world/handewadi.osm             # -> world/n_handewadi.sdf + world/handewadi/*.obj
    python3 scripts/osm_to_world.py world/handewadi.osm --naive     # one model + mesh collision per building (slow)
    python3 scripts/osm_to_world.py world/handewadi.osm --origin 18.453725,73.927573 --home world/n_small_world.sdf
                                                                    # (0, 0) on an empty plot, and Nihok's home there

OpenStreetMap stores a place as nodes (points with lat/lon), ways (ordered lists of nodes: a road, or a closed
outline like a building) and relations (groups of ways), each with tags (key=value): building=yes,
building:levels=3, height=12, highway=residential, leisure=pitch, name=...

What it builds:
  * the map is projected to metres around --origin (east = x, north = y), so (0, 0) is a street corner
  * buildings: each closed way tagged building= is extruded to its height: height= if tagged, else
    building:levels x LEVEL_H, else DEFAULT_LEVELS; the footprint is triangulated for the roof
  * roads and paths: flat strips, width by highway= type, 3 cm above the ground (closer flickers at a distance), no collision (you drive on
    the ground plane)
  * pitches: flat green areas
  * default: ONE visual mesh for all buildings, and one collision box per building (the footprint's smallest
    rotated rectangle): few, simple shapes for the physics engine. --naive: one model per building with its
    own triangle mesh as collision, to measure the difference
  * --home: the wall pieces, obstacles and room lights of a world built in the GUI (S1E1.2's n_small_world.sdf),
    copied in as they are, so that building stands at (0, 0) in the neighbourhood: Nihok's home
  * a README in the output folder: the source, the licence (OSM data is ODbL: credit OpenStreetMap contributors)

Map data (c) OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright
"""
import argparse
import math
import os
import xml.etree.ElementTree as ET

LEVEL_H = 3.0          # m per storey
DEFAULT_LEVELS = 2     # when the data has no height and no levels
ROAD_W = {"trunk": 10.0, "primary": 9.0, "secondary": 8.0, "tertiary": 7.0, "residential": 5.0, "unclassified": 5.0,
          "service": 3.5, "footway": 1.5, "path": 1.5, "cycleway": 1.5, "track": 3.0, "pedestrian": 4.0}
EARTH_R = 6378137.0
MARGIN = 60.0          # m of ground kept around the outermost buildings


# ---------------------------------------------------------------- reading the map
def read_osm(path):
    root = ET.parse(path).getroot()
    nodes = {n.get("id"): (float(n.get("lat")), float(n.get("lon"))) for n in root.iter("node")}
    ways = []
    for w in root.iter("way"):
        refs = [nd.get("ref") for nd in w.iter("nd")]
        tags = {t.get("k"): t.get("v") for t in w.iter("tag")}
        if all(r in nodes for r in refs):
            ways.append({"id": w.get("id"), "refs": refs, "tags": tags})
    return nodes, ways


def projector(lat0, lon0):
    """lat/lon -> metres east, north of (lat0, lon0): a local flat map, fine for a few kilometres."""
    k = math.cos(math.radians(lat0))
    return lambda lat, lon: (math.radians(lon - lon0) * EARTH_R * k, math.radians(lat - lat0) * EARTH_R)


def height(tags):
    h = tags.get("height", "").replace("m", "").strip()
    try:
        return float(h)
    except ValueError:
        pass
    try:
        return max(1.0, float(tags.get("building:levels", ""))) * LEVEL_H
    except ValueError:
        return DEFAULT_LEVELS * LEVEL_H


# ---------------------------------------------------------------- geometry
def area(poly):
    return 0.5 * sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(poly, poly[1:] + poly[:1]))


def triangulate(poly):
    """Ear clipping: a simple polygon (counter-clockwise) -> triangles as index triples."""
    idx = list(range(len(poly)))
    tris, guard = [], 0
    def inside(p, a, b, c):
        def s(p1, p2, p3): return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])
        d1, d2, d3 = s(p, a, b), s(p, b, c), s(p, c, a)
        return not ((d1 < 0 or d2 < 0 or d3 < 0) and (d1 > 0 or d2 > 0 or d3 > 0))
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0, i1, i2 = idx[k - 1], idx[k], idx[(k + 1) % len(idx)]
            a, b, c = poly[i0], poly[i1], poly[i2]
            if (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) <= 1e-9:
                continue                                       # reflex corner: not an ear
            if any(inside(poly[j], a, b, c) for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2)); idx.pop(k); break
        else:
            break                                              # degenerate outline: give up on the rest
    if len(idx) == 3:
        tris.append(tuple(idx))
    return tris


def hull(points):
    pts = sorted(set(points))
    if len(pts) < 3:
        return pts
    def cross(o, a, b): return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])
    lo, hi = [], []
    for p in pts:
        while len(lo) >= 2 and cross(lo[-2], lo[-1], p) <= 0: lo.pop()
        lo.append(p)
    for p in reversed(pts):
        while len(hi) >= 2 and cross(hi[-2], hi[-1], p) <= 0: hi.pop()
        hi.append(p)
    return lo[:-1] + hi[:-1]


def min_rect(poly):
    """The smallest rotated rectangle around a footprint: (cx, cy, length, width, yaw)."""
    h = hull(poly); best = None
    for (x0, y0), (x1, y1) in zip(h, h[1:] + h[:1]):
        yaw = math.atan2(y1 - y0, x1 - x0); c, s = math.cos(yaw), math.sin(yaw)
        u = [x * c + y * s for x, y in h]; v = [-x * s + y * c for x, y in h]
        a = (max(u) - min(u)) * (max(v) - min(v))
        if best is None or a < best[0]:
            mu, mv = (max(u) + min(u)) / 2, (max(v) + min(v)) / 2
            best = (a, mu * c - mv * s, mu * s + mv * c, max(u) - min(u), max(v) - min(v), yaw)
    return best[1:]


class Mesh:
    def __init__(self): self.v, self.f = [], []
    def add(self, verts, faces):
        o = len(self.v); self.v += verts; self.f += [tuple(i + o for i in t) for t in faces]
    def write(self, path):
        with open(path, "w") as f:
            f.write("# osm_to_world.py; map data (c) OpenStreetMap contributors, ODbL\n")
            f.writelines(f"v {x:.3f} {y:.3f} {z:.3f}\n" for x, y, z in self.v)
            # one normal per face: the physics engine drops a mesh without normals (and ODE then crashes)
            for k, (a, b, c) in enumerate(self.f):
                (x0, y0, z0), (x1, y1, z1), (x2, y2, z2) = self.v[a], self.v[b], self.v[c]
                ux, uy, uz, vx, vy, vz = x1 - x0, y1 - y0, z1 - z0, x2 - x0, y2 - y0, z2 - z0
                n = (uy * vz - uz * vy, uz * vx - ux * vz, ux * vy - uy * vx); L = math.sqrt(sum(q * q for q in n)) or 1
                f.write(f"vn {n[0] / L:.4f} {n[1] / L:.4f} {n[2] / L:.4f}\n")
                f.write(f"f {a + 1}//{k + 1} {b + 1}//{k + 1} {c + 1}//{k + 1}\n")


def building_mesh(poly, h):
    """Walls (two triangles per edge) and a flat roof."""
    n = len(poly); verts = [(x, y, 0.0) for x, y in poly] + [(x, y, h) for x, y in poly]
    faces = []
    for i in range(n):
        j = (i + 1) % n
        faces += [(i, j, n + j), (i, n + j, n + i)]
    faces += [(n + a, n + b, n + c) for a, b, c in triangulate(poly)]
    return verts, faces


def strip_mesh(line, width, z):
    """A flat band along a polyline (roads), as quads between offset points."""
    verts, faces = [], []
    for k, (x, y) in enumerate(line):
        a = line[max(k - 1, 0)]; b = line[min(k + 1, len(line) - 1)]
        dx, dy = b[0] - a[0], b[1] - a[1]; L = math.hypot(dx, dy) or 1.0
        nx, ny = -dy / L * width / 2, dx / L * width / 2
        verts += [(x + nx, y + ny, z), (x - nx, y - ny, z)]
        if k:
            i = 2 * k
            faces += [(i - 2, i - 1, i + 1), (i - 2, i + 1, i)]
    return verts, faces


def flat_mesh(poly, z):
    return [(x, y, z) for x, y in poly], triangulate(poly)


# ---------------------------------------------------------------- the world
def material(rgb):
    r, g, b = rgb
    return (f"<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse>"
            f"<specular>0.05 0.05 0.05 1</specular></material>")


def mesh_visual(name, uri, rgb):
    return f"<visual name='{name}'><geometry><mesh><uri>{uri}</uri></mesh></geometry>{material(rgb)}</visual>"


WORLD_HEAD = """<?xml version="1.0"?>
<!-- Generated by scripts/osm_to_world.py from {src}. Re-run the script; don't edit this file.
     Map data (c) OpenStreetMap contributors, ODbL 1.0, https://www.openstreetmap.org/copyright -->
<sdf version='1.10'>
  <world name='nihok'>
    <physics name='1ms' type='ignored'>
      <max_step_size>0.001</max_step_size>
      <real_time_factor>1</real_time_factor>
      <real_time_update_rate>1000</real_time_update_rate>
    </physics>
    <plugin name='gz::sim::systems::Physics' filename='gz-sim-physics-system'/>
    <plugin name='gz::sim::systems::UserCommands' filename='gz-sim-user-commands-system'/>
    <plugin name='gz::sim::systems::SceneBroadcaster' filename='gz-sim-scene-broadcaster-system'/>
    <plugin name='gz::sim::systems::Contact' filename='gz-sim-contact-system'/>
    <plugin name='gz::sim::systems::Imu' filename='gz-sim-imu-system'/>
    <plugin name='gz::sim::systems::Sensors' filename='gz-sim-sensors-system'><render_engine>ogre2</render_engine></plugin>
    <gravity>0 0 -9.8</gravity>
    <magnetic_field>5.5645e-06 2.28758e-05 -4.23884e-05</magnetic_field>
    <atmosphere type='adiabatic'/>
    <scene><ambient>0.45 0.45 0.45 1</ambient><background>0.72 0.8 0.9 1</background><shadows>true</shadows></scene>
    <light name='sun' type='directional'>
      <pose>0 0 50 0 0 0</pose><cast_shadows>true</cast_shadows>
      <diffuse>0.85 0.83 0.78 1</diffuse><specular>0.2 0.2 0.2 1</specular><direction>-0.4 0.3 -0.85</direction>
    </light>
    <model name='ground_plane'><static>true</static><link name='link'>
      <collision name='collision'><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size></plane></geometry></collision>
      <visual name='visual'><geometry><plane><normal>0 0 1</normal><size>{g} {g}</size></plane></geometry>{ground}</visual>
    </link></model>
"""


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("osm")
    ap.add_argument("--origin", help="lat,lon of (0, 0): default, the centre of the data")
    ap.add_argument("--name", help="world name for the output files (default: from the .osm file name)")
    ap.add_argument("--naive", action="store_true", help="one model and a mesh collision per building")
    ap.add_argument("--home", help="a world whose <include>d models and point lights stand at (0, 0) (n_small_world.sdf)")
    o = ap.parse_args()

    nodes, ways = read_osm(o.osm)
    if o.origin:
        lat0, lon0 = map(float, o.origin.split(","))
    else:                                                  # the road point nearest the middle of the buildings
        bl = [nodes[r] for w in ways if "building" in w["tags"] for r in w["refs"]]
        mid = (sum(p[0] for p in bl) / len(bl), sum(p[1] for p in bl) / len(bl))
        road = [nodes[r] for w in ways if w["tags"].get("highway") in ROAD_W and ROAD_W[w["tags"]["highway"]] >= 3
                for r in w["refs"]]
        lat0, lon0 = min(road, key=lambda p: (p[0] - mid[0]) ** 2 + (p[1] - mid[1]) ** 2)
    xy = projector(lat0, lon0)
    pts = {k: xy(*v) for k, v in nodes.items()}
    # the area kept: the buildings plus a margin; roads that run on beyond it are cut at its edge
    bxy = [pts[r] for w in ways if "building" in w["tags"] for r in w["refs"]]
    box = (min(p[0] for p in bxy) - MARGIN, min(p[1] for p in bxy) - MARGIN,
           max(p[0] for p in bxy) + MARGIN, max(p[1] for p in bxy) + MARGIN)
    def inside(p): return box[0] <= p[0] <= box[2] and box[1] <= p[1] <= box[3]

    name = o.name or os.path.splitext(os.path.basename(o.osm))[0]
    out_dir = os.path.dirname(os.path.abspath(o.osm))
    mesh_dir = os.path.join(out_dir, name); os.makedirs(mesh_dir, exist_ok=True)
    suffix = "_naive" if o.naive else ""
    world_path = os.path.join(out_dir, f"n_{name}{suffix}.sdf")

    buildings, roads, pitches = [], [], []
    for w in ways:
        line = [pts[r] for r in w["refs"]]
        closed = len(w["refs"]) > 3 and w["refs"][0] == w["refs"][-1]
        t = w["tags"]
        if "building" in t and closed:
            poly = line[:-1]
            if area(poly) < 0: poly.reverse()
            buildings.append((w, poly, height(t)))
        elif "highway" in t and len(line) > 1:
            run = []
            for p in line + [None]:                        # split the road where it leaves the area
                if p is not None and inside(p):
                    run.append(p); continue
                if len(run) > 1: roads.append((run, ROAD_W.get(t["highway"], 4.0)))
                run = []
        elif t.get("leisure") == "pitch" and closed:
            poly = line[:-1]
            if area(poly) < 0: poly.reverse()
            pitches.append(poly)

    ground = int(2 * max(abs(v) for v in box)) + 20
    sdf = [WORLD_HEAD.format(src=os.path.basename(o.osm), g=ground, ground=material((0.62, 0.58, 0.48)))]

    # roads and pitches: one mesh each, visual only
    road_mesh, pitch_mesh = Mesh(), Mesh()
    for line, wdt in roads: road_mesh.add(*strip_mesh(line, wdt, 0.03))
    for poly in pitches: pitch_mesh.add(*flat_mesh(poly, 0.02))
    road_mesh.write(os.path.join(mesh_dir, "roads.obj")); pitch_mesh.write(os.path.join(mesh_dir, "pitches.obj"))
    sdf.append("    <model name='ground_marks'><static>true</static><link name='link'>"
               + mesh_visual("roads", f"{name}/roads.obj", (0.32, 0.32, 0.34))
               + mesh_visual("pitches", f"{name}/pitches.obj", (0.35, 0.55, 0.3)) + "</link></model>\n")

    tris = sum(len(f) for f in (road_mesh.f, pitch_mesh.f))
    wall = (0.86, 0.8, 0.7)
    if o.naive:
        for i, (w, poly, h) in enumerate(buildings):
            m = Mesh(); m.add(*building_mesh(poly, h)); tris += len(m.f)
            fn = f"b{i:02d}.obj"; m.write(os.path.join(mesh_dir, fn))
            uri = f"{name}/{fn}"
            sdf.append(f"    <model name='building_{i:02d}'><static>true</static><link name='link'>"
                       f"<collision name='c'><geometry><mesh><uri>{uri}</uri></mesh></geometry></collision>"
                       + mesh_visual("v", uri, wall) + "</link></model>\n")
        shapes = len(buildings)
    else:
        allb = Mesh(); boxes = []
        for i, (w, poly, h) in enumerate(buildings):
            allb.add(*building_mesh(poly, h))
            cx, cy, L, W, yaw = min_rect(poly)
            boxes.append(f"<collision name='c{i:02d}'><pose>{cx:.3f} {cy:.3f} {h / 2:.3f} 0 0 {yaw:.4f}</pose>"
                         f"<geometry><box><size>{L:.3f} {W:.3f} {h:.3f}</size></box></geometry></collision>")
        allb.write(os.path.join(mesh_dir, "buildings.obj")); tris += len(allb.f)
        sdf.append("    <model name='buildings'><static>true</static><link name='link'>" + "".join(boxes)
                   + mesh_visual("v", f"{name}/buildings.obj", wall) + "</link></model>\n")
        shapes = len(boxes)
    if o.home:                                             # Nihok's home: S1E1.2's pieces, at their own poses
        home = ET.parse(o.home).getroot().find("world")
        parts = list(home.iter("include")) + [l for l in home.iter("light") if l.get("type") == "point"]
        for e in parts: ET.indent(e, "  ", level=2)
        sdf.append("    <!-- Nihok's home: " + os.path.basename(o.home) + " -->\n"
                   + "".join("    " + ET.tostring(e, encoding="unicode").strip() + "\n" for e in parts))
    sdf.append("  </world>\n</sdf>\n")
    open(world_path, "w").write("".join(sdf))

    with open(os.path.join(mesh_dir, "README.md"), "w") as f:
        f.write(f"# {name}: made from OpenStreetMap\n\nSource: `{os.path.basename(o.osm)}` (OpenStreetMap export).\n"
                "Rebuild: `python3 scripts/osm_to_world.py world/" + os.path.basename(o.osm) + (f" --origin {o.origin}" if o.origin else "")
                + (f" --home world/{os.path.basename(o.home)}" if o.home else "") + "`\n\n"
                "Map data (c) OpenStreetMap contributors, available under the Open Database Licence (ODbL 1.0):\n"
                "https://www.openstreetmap.org/copyright\n")
    print(f"{os.path.basename(world_path)}: {len(buildings)} buildings (heights {min(b[2] for b in buildings):.0f}-"
          f"{max(b[2] for b in buildings):.0f} m), {len(roads)} roads/paths, {len(pitches)} pitches; "
          f"{box[2] - box[0]:.0f} x {box[3] - box[1]:.0f} m; origin {lat0:.6f},{lon0:.6f}; {tris} triangles; "
          f"{shapes} building collision {'meshes' if o.naive else 'boxes'}" + (f"; home: {len(parts)} pieces and lights" if o.home else ""))


if __name__ == "__main__":
    main()
