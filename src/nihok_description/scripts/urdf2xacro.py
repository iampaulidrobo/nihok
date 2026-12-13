#!/usr/bin/env python3
"""Turn a URDF exported from Blender (Phobos etc.) into a xacro for this package.

    # Nihok: Blender exports urdf/my_robot.urdf, the launch files load urdf/n_s_my_robot.urdf.xacro
    python3 scripts/urdf2xacro.py urdf/my_robot.urdf --out urdf/n_s_my_robot.urdf.xacro

    python3 scripts/urdf2xacro.py robot.urdf            # writes urdf/<robot name>.urdf.xacro
    python3 scripts/urdf2xacro.py robot.urdf --launch   # also launch/<robot>.launch.py + rviz/<robot>.rviz

What it does, every time you re-export from Blender:
  * adds the xacro namespace and includes urdf/*.gazebo.xacro (materials, sensors, plugins)
  * drops Blender's default materials ("Material", "Material.016") and any material an include already defines
  * colours each link's visuals from urdf/colors.txt (link pattern -> material name)
  * fixes joints from urdf/joints.txt (joint pattern -> type, axis, limits, effort, velocity, damping):
    Blender's diagonal axes and effort=0 limits never reach the simulator
  * with --base-link NAME, adds a massless root link on the floor under the exported root (KDL ignores a
    root link's inertia, and Nav2 wants a frame on the floor), at the depth of the lowest collision shape
  * rewrites mesh paths (absolute, relative, file://) to package://<pkg>/meshes/... and copies the mesh files
  * warns about moving joints exported with effort=0 / velocity=0 (Gazebo cannot drive them)

The generated xacro is overwritten on each run, so keep hand edits in the included
*.gazebo.xacro files, urdf/colors.txt or urdf/joints.txt, not in the generated file.
"""
import argparse
import fnmatch
import math
import os
import re
import shutil
import sys
import xml.etree.ElementTree as ET

XACRO_NS = "http://www.ros.org/wiki/xacro"
ET.register_namespace("xacro", XACRO_NS)
BLENDER_DEFAULT_MATERIAL = re.compile(r"^Material(\.\d+)?$")
MESH_EXTS = (".stl", ".dae", ".obj", ".ply", ".glb", ".gltf")


def parse(path):
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    return ET.parse(path, parser)


def package_name(pkg_dir):
    try:
        name = ET.parse(os.path.join(pkg_dir, "package.xml")).getroot().findtext("name")
        if name:
            return name.strip()
    except (OSError, ET.ParseError):
        pass
    sys.exit(f"No package.xml with a <name> in {pkg_dir}; pass --package")


def read_colors(path):
    """Lines like `n_h*_link  green` or `n_left*: blue`. First matching pattern wins. # starts a comment."""
    rules = []
    if not path or not os.path.exists(path):
        return rules
    with open(path) as f:
        for n, line in enumerate(f, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            parts = line.replace(":", " ").split()
            if len(parts) != 2:
                sys.exit(f"{path}:{n}: expected `<link pattern> <material>`, got {line!r}")
            rules.append((parts[0], parts[1]))
    return rules


JOINT_KEYS = {"type", "axis", "lower", "upper", "effort", "velocity", "damping", "friction"}


def read_joints(path):
    """Lines like `n_v*primary_joint  axis=0,1,0  lower=0 upper=2.4  effort=250`. First matching pattern wins."""
    rules = []
    if not path or not os.path.exists(path):
        return rules
    with open(path) as f:
        for n, line in enumerate(f, 1):
            line = line.split("#", 1)[0].strip()
            if not line:
                continue
            pattern, *pairs = line.split()
            fields = {}
            for pair in pairs:
                k, _, v = pair.partition("=")
                if k not in JOINT_KEYS or not v:
                    sys.exit(f"{path}:{n}: unknown or empty {pair!r} (keys: {', '.join(sorted(JOINT_KEYS))})")
                fields[k] = v
            rules.append((pattern, fields))
    return rules


def fix_joint(joint, fields):
    """Apply one joints.txt rule to a <joint>; returns a short description of what changed."""
    changed = []
    kind = fields.get("type", joint.get("type"))
    if kind != joint.get("type"):
        changed.append(f"{joint.get('type')}->{kind}")
        joint.set("type", kind)
    if kind == "fixed":
        for tag in ("axis", "limit", "dynamics"):
            for el in joint.findall(tag):
                joint.remove(el)
        return changed
    if "axis" in fields:
        xyz = " ".join(f"{float(v):g}" for v in fields["axis"].split(","))
        axis = joint.find("axis")
        if axis is None:
            axis = ET.SubElement(joint, "axis")
        old = [float(v) for v in (axis.get("xyz") or "1 0 0").split()]
        if any(abs(a - float(b)) > 1e-6 for a, b in zip(old, xyz.split())):
            changed.append(f"axis {axis.get('xyz')} -> {xyz}")
            axis.set("xyz", xyz)
    limit = joint.find("limit")
    if limit is None:
        limit = ET.SubElement(joint, "limit")
    for k in ("lower", "upper", "effort", "velocity"):
        if k in fields:
            limit.set(k, fields[k])
    if kind == "continuous":            # a continuous joint has no position limits
        limit.attrib.pop("lower", None)
        limit.attrib.pop("upper", None)
    if "damping" in fields or "friction" in fields:
        dyn = joint.find("dynamics")
        if dyn is None:
            dyn = ET.SubElement(joint, "dynamics")
        for k in ("damping", "friction"):
            if k in fields:
                dyn.set(k, fields[k])
    return changed


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def _origin(el):
    o = el.find("origin") if el is not None else None
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return _rpy(*rpy), xyz


def _compose(A, B):
    (Ra, ta), (Rb, tb) = A, B
    R = [[sum(Ra[i][k] * Rb[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
    t = [sum(Ra[i][k] * tb[k] for k in range(3)) + ta[i] for i in range(3)]
    return R, t


def lowest_point(robot, root):
    """Lowest z of any collision shape below the root link, every joint at zero (the pose it spawns in)."""
    I = ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0])
    frames, todo = {root: I}, [root]
    by_parent = {}
    for j in robot.findall("joint"):
        by_parent.setdefault(j.find("parent").get("link"), []).append(j)
    while todo:
        parent = todo.pop()
        for j in by_parent.get(parent, []):
            child = j.find("child").get("link")
            frames[child] = _compose(frames[parent], _origin(j))
            todo.append(child)
    low = math.inf
    for link in robot.findall("link"):
        if link.get("name") not in frames:
            continue
        for col in link.findall("collision"):
            R, t = _compose(frames[link.get("name")], _origin(col))
            g = col.find("geometry")
            shape = g[0] if g is not None and len(g) else None
            if shape is None:
                continue
            if shape.tag == "box":
                hx, hy, hz = (float(v) / 2 for v in shape.get("size").split())
                corners = [(sx * hx, sy * hy, sz * hz) for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]
                low = min(low, min(sum(R[2][k] * c[k] for k in range(3)) + t[2] for c in corners))
            elif shape.tag == "sphere":
                low = min(low, t[2] - float(shape.get("radius")))
            elif shape.tag == "cylinder":
                r, half = float(shape.get("radius")), float(shape.get("length")) / 2
                az = R[2][2]                       # the cylinder's axis, z component
                low = min(low, t[2] - abs(az) * half - r * math.sqrt(max(0.0, 1 - az * az)))
    return 0.0 if low == math.inf else low


def materials_defined_in(path):
    try:
        root = parse(path).getroot()
    except (OSError, ET.ParseError) as e:
        print(f"  ! could not read {path}: {e}")
        return set()
    return {m.get("name") for m in root.findall("material") if m.get("name")}


def mesh_target(filename, urdf_dir):
    """Return (source path on disk or None, path relative to meshes/)."""
    if filename.startswith("package://"):
        return None, None  # already a package URI, leave alone
    path = filename[len("file://"):] if filename.startswith("file://") else filename
    src = path if os.path.isabs(path) else os.path.normpath(os.path.join(urdf_dir, path))
    parts = path.replace("\\", "/").split("/")
    rel = "/".join(parts[parts.index("meshes") + 1:]) if "meshes" in parts[:-1] else parts[-1]
    return src, rel


def ensure_installed(pkg_dir, dirs):
    """Make sure CMakeLists.txt installs these package dirs into share/."""
    cmake = os.path.join(pkg_dir, "CMakeLists.txt")
    if not os.path.exists(cmake):
        return
    text = open(cmake).read()
    installed = set()
    for block in re.findall(r"install\s*\(\s*DIRECTORY([^)]*)DESTINATION", text):
        installed.update(block.split())
    missing = [d for d in dirs if d not in installed]
    if not missing:
        return
    line = f"install(DIRECTORY {' '.join(missing)} DESTINATION share/${{PROJECT_NAME}})\n"
    text = text.replace("ament_package()", line + "\nament_package()", 1) if "ament_package()" in text else text + line
    open(cmake, "w").write(text)
    print(f"  CMakeLists.txt now installs: {', '.join(missing)}")


def convert(args):
    pkg_dir = os.path.abspath(args.pkg_dir)
    pkg = args.package or package_name(pkg_dir)
    urdf_dir = os.path.join(pkg_dir, "urdf")
    os.makedirs(urdf_dir, exist_ok=True)

    tree = parse(args.urdf)
    robot = tree.getroot()
    if robot.tag != "robot":
        sys.exit(f"{args.urdf}: root element is <{robot.tag}>, expected <robot>")
    if any(el.tag.startswith("{" + XACRO_NS) for el in robot.iter() if isinstance(el.tag, str)):
        sys.exit(f"{args.urdf} is already a xacro")
    name = args.name or robot.get("name") or "robot"
    robot.set("name", name)
    out = os.path.abspath(args.out) if args.out else os.path.join(urdf_dir, f"{name}.urdf.xacro")
    in_dir = os.path.dirname(os.path.abspath(args.urdf))

    # ---- includes
    if args.include is not None:
        includes = [os.path.abspath(p) for p in args.include]
    elif args.no_auto_include:
        includes = []
    else:
        includes = sorted(os.path.join(urdf_dir, f) for f in os.listdir(urdf_dir) if f.endswith(".gazebo.xacro"))
    included_materials = set()
    for inc in includes:
        included_materials |= materials_defined_in(inc)

    # ---- materials
    dropped = []
    for m in list(robot.findall("material")):
        n = m.get("name", "")
        if n in included_materials or (BLENDER_DEFAULT_MATERIAL.match(n) and not args.keep_blender_materials):
            robot.remove(m)
            dropped.append(n)
    defined = included_materials | {m.get("name") for m in robot.findall("material")}

    rules = read_colors(args.colors or os.path.join(urdf_dir, "colors.txt"))
    colored, unknown = 0, set()
    for link in robot.findall("link"):
        color = next((mat for pat, mat in rules if fnmatch.fnmatchcase(link.get("name", ""), pat)), None)
        for visual in link.findall("visual"):
            mat = visual.find("material")
            if mat is not None and BLENDER_DEFAULT_MATERIAL.match(mat.get("name", "")) and not args.keep_blender_materials:
                visual.remove(mat)
                mat = None
            if color:
                if mat is not None:
                    visual.remove(mat)
                ET.SubElement(visual, "material", name=color)
                colored += 1
                if color not in defined:
                    unknown.add(color)

    # ---- meshes
    meshes_dir = os.path.join(pkg_dir, "meshes")
    copied, missing, rewritten = 0, [], 0
    for mesh in robot.iter("mesh"):
        src, rel = mesh_target(mesh.get("filename", ""), in_dir)
        if rel is None:
            continue
        mesh.set("filename", f"package://{pkg}/meshes/{rel}")
        rewritten += 1
        dst = os.path.join(meshes_dir, rel)
        if os.path.exists(src):
            if os.path.abspath(src) != os.path.abspath(dst) and not args.no_copy_meshes:
                os.makedirs(os.path.dirname(dst), exist_ok=True)
                if not os.path.exists(dst) or os.path.getmtime(src) > os.path.getmtime(dst):
                    shutil.copy2(src, dst)
                    copied += 1
        elif not os.path.exists(dst):
            missing.append(src)
    # Phobos also exports meshes next to the URDF without referencing every LOD; nothing else to do.

    # ---- joints: Blender's leftovers fixed from joints.txt
    jrules = read_joints(args.joints or os.path.join(urdf_dir, "joints.txt"))
    fixed_joints = []
    for joint in robot.findall("joint"):
        fields = next((f for pat, f in jrules if fnmatch.fnmatchcase(joint.get("name", ""), pat)), None)
        if fields is not None:
            changed = fix_joint(joint, fields)
            fixed_joints.append((joint.get("name"), changed))

    # ---- joints Gazebo can't move
    stuck = [j.get("name") for j in robot.findall("joint")
             if j.get("type") in ("revolute", "continuous", "prismatic") and j.find("limit") is not None
             and float(j.find("limit").get("effort", "0") or 0) == 0
             and float(j.find("limit").get("velocity", "0") or 0) == 0]

    # ---- KDL (robot_state_publisher) ignores inertia on the root link; a massless base_link fixes it
    root = root_link(robot)
    root_el = next(l for l in robot.findall("link") if l.get("name") == root) if robot.findall("link") else None
    if args.base_link and root != args.base_link:
        height = -lowest_point(robot, root)
        base = ET.Element("link", name=args.base_link)
        joint = ET.Element("joint", name=f"{args.base_link}_to_{root}", type="fixed")
        ET.SubElement(joint, "parent", link=args.base_link)
        ET.SubElement(joint, "child", link=root)
        ET.SubElement(joint, "origin", xyz=f"0 0 {height:.5f}", rpy="0 0 0")
        robot.insert(0, joint)
        robot.insert(0, base)
        print(f"  added {args.base_link} on the floor, {height:.3f} m under {root}")
    elif root_el is not None and root_el.find("inertial") is not None:
        print(f"  ! root link {root} has inertia, which robot_state_publisher ignores; add --base-link base_link")

    # ---- includes go first, after a note that this file is generated
    position = 0
    note = ET.Comment(f" Generated by scripts/urdf2xacro.py from {os.path.basename(args.urdf)}. "
                      "Re-run it after each Blender export; hand edits belong in the included files. ")
    robot.insert(position, note)
    for inc in includes:
        rel = os.path.relpath(inc, pkg_dir)
        position += 1
        robot.insert(position, ET.Element(f"{{{XACRO_NS}}}include", filename=f"$(find {pkg})/{rel}"))

    ET.indent(tree, space="  ")
    with open(out, "w") as f:
        f.write('<?xml version="1.0"?>\n')
        f.write(ET.tostring(robot, encoding="unicode"))
        f.write("\n")

    # ---- report
    links, joints = len(robot.findall("link")), len(robot.findall("joint"))
    print(f"Wrote {os.path.relpath(out, pkg_dir)}  ({links} links, {joints} joints, package '{pkg}')")
    for inc in includes:
        print(f"  includes {os.path.relpath(inc, pkg_dir)}")
    if dropped:
        print(f"  dropped materials: {', '.join(dropped)}")
    if rules:
        print(f"  coloured {colored} visuals from {len(rules)} rules")
    for c in sorted(unknown):
        print(f"  ! material '{c}' is not defined in the URDF or the includes")
    if rewritten:
        print(f"  {rewritten} mesh paths -> package://{pkg}/meshes/ ({copied} files copied)")
        ensure_installed(pkg_dir, ["meshes"])
    for m in missing:
        print(f"  ! mesh not found: {m}")
    if jrules:
        print(f"  {len(fixed_joints)} joints set from joints.txt")
        for name, changed in fixed_joints:
            if changed:
                print(f"    {name}: {', '.join(changed)}")
        unmatched = [j.get("name") for j in robot.findall("joint")
                     if j.get("type") != "fixed" and not any(fnmatch.fnmatchcase(j.get("name", ""), p) for p, _ in jrules)]
        if unmatched:
            print(f"  ! not in joints.txt: {', '.join(unmatched)}")
    if stuck:
        print(f"  ! {len(stuck)} moving joints have effort=0 and velocity=0; set them in Blender to drive them in Gazebo:")
        print(f"    {', '.join(stuck)}")

    if args.launch:
        write_launch(pkg_dir, pkg, name, robot, args.force)
    return out


def root_link(robot):
    children = {j.find("child").get("link") for j in robot.findall("joint") if j.find("child") is not None}
    roots = [l.get("name") for l in robot.findall("link") if l.get("name") not in children]
    return roots[0] if roots else "base_link"


def write_launch(pkg_dir, pkg, name, robot, force):
    def first(folder, ext):
        d = os.path.join(pkg_dir, folder)
        files = sorted(f for f in os.listdir(d) if f.endswith(ext)) if os.path.isdir(d) else []
        return f"{folder}/{files[0]}" if files else None

    world, bridge = first("world", ".sdf"), first("param", ".yaml")
    launch_path = os.path.join(pkg_dir, "launch", f"{name}.launch.py")
    rviz_path = os.path.join(pkg_dir, "rviz", f"{name}.rviz")
    for path, text in ((launch_path, LAUNCH.format(pkg=pkg, name=name, world=world, bridge=bridge)),
                       (rviz_path, RVIZ.format(frame=root_link(robot)))):
        rel = os.path.relpath(path, pkg_dir)
        if os.path.exists(path) and not force:
            print(f"  kept existing {rel} (use --force to overwrite)")
            continue
        os.makedirs(os.path.dirname(path), exist_ok=True)
        open(path, "w").write(text)
        print(f"  wrote {rel}")
    ensure_installed(pkg_dir, ["launch", "urdf", "rviz"])


LAUNCH = '''"""{name}: robot_state_publisher fed by the xacro, with RViz or Gazebo. Generated by scripts/urdf2xacro.py.

    ros2 launch {pkg} {name}.launch.py              # RViz + joint sliders
    ros2 launch {pkg} {name}.launch.py sim:=true    # Gazebo (gz sim) + ros_gz bridge
    ros2 launch {pkg} {name}.launch.py model:=/path/other.urdf.xacro
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PKG = "{pkg}"
ROBOT = "{name}"
WORLD = {world!r}     # relative to the package share, None = empty world
BRIDGE = {bridge!r}   # ros_gz_bridge config, None = no bridge


def generate_launch_description():
    share = get_package_share_directory(PKG)
    sim = LaunchConfiguration("sim")
    model = LaunchConfiguration("model")

    robot_description = ParameterValue(Command(["xacro ", model]), value_type=str)
    world = os.path.join(share, WORLD) if WORLD else "empty.sdf"

    actions = [
        DeclareLaunchArgument("sim", default_value="false", description="true = Gazebo, false = RViz"),
        DeclareLaunchArgument("model", default_value=os.path.join(share, "urdf", ROBOT + ".urdf.xacro")),
        # lets Gazebo resolve package://{pkg}/meshes/...
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH",
                               os.pathsep.join(filter(None, [os.environ.get("GZ_SIM_RESOURCE_PATH"), os.path.dirname(share)]))),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{{"robot_description": robot_description,
                           "use_sim_time": ParameterValue(sim, value_type=bool)}}]),

        # ---- RViz
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui",
             condition=UnlessCondition(sim)),
        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(share, "rviz", ROBOT + ".rviz")], condition=UnlessCondition(sim)),

        # ---- Gazebo
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution([FindPackageShare("ros_gz_sim"), "launch", "gz_sim.launch.py"])),
            launch_arguments={{"gz_args": f"-r -v4 {{world}}"}}.items(),
            condition=IfCondition(sim)),
        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", ROBOT, "-topic", "robot_description"], condition=IfCondition(sim)),
    ]
    if BRIDGE:
        actions.append(Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
                            arguments=["--ros-args", "-p", "config_file:=" + os.path.join(share, BRIDGE)],
                            condition=IfCondition(sim)))
    return LaunchDescription(actions)
'''

RVIZ = """Panels:
  - Class: rviz_common/Displays
    Name: Displays
Visualization Manager:
  Class: ""
  Displays:
    - Class: rviz_default_plugins/Grid
      Name: Grid
      Enabled: true
      Reference Frame: <Fixed Frame>
    - Class: rviz_default_plugins/RobotModel
      Name: RobotModel
      Enabled: true
      Description Source: Topic
      Description Topic:
        Value: /robot_description
        Depth: 5
        Durability Policy: Transient Local
        History Policy: Keep Last
        Reliability Policy: Reliable
    - Class: rviz_default_plugins/TF
      Name: TF
      Enabled: true
      Show Names: false
  Global Options:
    Fixed Frame: {frame}
    Background Color: 48; 48; 48
  Tools:
    - Class: rviz_default_plugins/Interact
    - Class: rviz_default_plugins/MoveCamera
  Views:
    Current:
      Class: rviz_default_plugins/Orbit
      Name: Current View
      Distance: 1.5
      Target Frame: <Fixed Frame>
      Value: Orbit (rviz)
    Saved: ~
Window Geometry:
  Height: 800
  Width: 1200
"""


def main():
    here = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("urdf", help="URDF exported from Blender")
    p.add_argument("--pkg-dir", default=here, help="ROS package to write into (default: this script's package)")
    p.add_argument("--package", help="package name for $(find) and package:// (default: from package.xml)")
    p.add_argument("--name", help="robot name and output file name (default: <robot name=> in the URDF)")
    p.add_argument("--out", help="xacro to write (default: urdf/<robot name>.urdf.xacro)")
    p.add_argument("--colors", help="link colour rules (default: urdf/colors.txt)")
    p.add_argument("--joints", help="joint rules (default: urdf/joints.txt)")
    p.add_argument("--include", nargs="*", help="xacro files to include (default: urdf/*.gazebo.xacro)")
    p.add_argument("--no-auto-include", action="store_true", help="include nothing unless --include is given")
    p.add_argument("--keep-blender-materials", action="store_true", help="keep Material / Material.NNN")
    p.add_argument("--no-copy-meshes", action="store_true", help="rewrite mesh paths but don't copy files")
    p.add_argument("--base-link", metavar="NAME", help="add a massless root link NAME on the floor under the exported root")
    p.add_argument("--launch", action="store_true", help="also write launch/<robot>.launch.py and rviz/<robot>.rviz")
    p.add_argument("--force", action="store_true", help="with --launch, overwrite existing launch/rviz files")
    convert(p.parse_args())


if __name__ == "__main__":
    main()
