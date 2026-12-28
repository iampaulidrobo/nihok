# Nihok

A transformable humanoid robot, built in the open, one YouTube episode at a time.

Nihok is designed in Blender, turned into a URDF with Phobos, and brought to life in ROS 2 Jazzy with
RViz and Gazebo Harmonic.

## What's here

```
nihok_ws/                  this repo is the ROS 2 workspace
├── blender/nihok.blend     the Blender model shown in S1E1 (open it with the Phobos add-on)
├── docker/                ROS 2 Jazzy + Gazebo Harmonic container, and the shell setup (bashrc)
├── design/pauli/          Pauli, the mobile form: pose study, constraints and what the xacro needs
└── src/
    └── nihok_description/ the robot: URDF/xacro, Gazebo world, RViz config, sensor bridge, launch files
```

## Run it

You need Docker. An NVIDIA GPU also needs the NVIDIA Container Toolkit; AMD and Intel GPUs work as they are
(`run.sh` picks the setup, or set `NIHOK_GPU=nvidia|dri|none`). Everything else is in the container.

```bash
cd docker
./run.sh colcon build --symlink-install                       # build the workspace (first run builds the image)
./run.sh                                                      # a shell inside, in /nihok_ws
```

Inside the container (`docker/bashrc` sources ROS and the workspace, and adds the short names):

| Launch file | Short name | What opens |
|---|---|---|
| `n_rviz.launch.py` | `nrviz` | RViz only, with sliders to move every joint |
| `n_gazebo.launch.py` | `ngazebo` | Gazebo only: world, robot, lidar/IMU/joint-state bridge (`lidar:=2d\|3d\|both`) |
| `n_combined.launch.py` | `ncombined` | Gazebo and RViz together (RViz shows the lidar scan) |

Each takes `model:=xacro` (default: colours, lidar, IMU, joint states) or `model:=urdf`
(the plain Blender export: no colours, no Gazebo plugins). The Gazebo ones also take `world:=`, `x:=` `y:=` `yaw:=` (where it spawns) and `z:=`: the spawn
height of `base_footprint`, the floor under the feet (default 0.05: it drops 5 cm, lands and holds its pose;
`model:=urdf` has no `base_footprint` and needs `z:=1.28`).
`nb` builds the workspace and re-sources it.

Naming: launch files for Nihok start with `n_`; Pauli (the mobile form) will use `p_`.

### The whole workspace in one window (Terminator)

One command sets up a [Terminator](https://gnome-terminator.org) layout with five tabs, two panes each, and every pane
already inside the container, printing what it's for:

| Tab | Left pane | Right pane |
|---|---|---|
| Build | `nb`: build and re-source | logs, test results |
| Sim | `ngazebo`: Gazebo + Nihok | `gz topic …/pose/info`: every link's pose |
| View | `nrviz`: RViz with joint sliders | `ros2 topic …` |
| Model | `check_urdf.py`, `urdf2xacro.py` after an export | the xacro |
| Git | `git` | a free shell |

```bash
sudo apt install terminator
docker/terminator/install.sh      # adds the "nihok" layout (your Terminator config is backed up first)
terminator -l nihok
```

Only the `nihok` layout and profile are written (plus Alt+1 … Alt+5 to jump to a tab, if those keys are free);
your other layouts and settings stay as they are.

## After a Blender export

Nihok is a suit you wear. Export from Phobos over `src/nihok_description/urdf/my_robot.urdf`, fit it around the
wearer (the Blender model is 0.95 m tall, every limb about half of a 6 ft person), then rebuild the xacro the
launch files load:

```bash
cd src/nihok_description
python3 scripts/fit_to_wearer.py          # my_robot.urdf -> my_robot_6ft.urdf: a suit for a 1.83 m, 75 kg wearer
python3 scripts/urdf2xacro.py urdf/my_robot_6ft.urdf --out urdf/n_s_my_robot.urdf.xacro --base-link base_footprint
python3 scripts/check_urdf.py urdf/n_s_my_robot.urdf.xacro      # should say "no problems found"
```

`fit_to_wearer.py` keeps every link, joint, axis and limit. It puts each joint on the wearer's joint (human
segment fractions of the height), makes each link a shell around the wearer's body part (1 cm padding, 2 cm wall,
4 cm soles, a helmet, a backpack for the battery), and sets the masses: the suit's own (shells, actuators,
battery: 68 kg) plus the wearer strapped into each link (`--wearer-mass 0` for the empty suit). 1.90 m tall
outside. [`design/draw_suit.py`](design/draw_suit.py) draws it with the
wearer inside:

![Nihok as a suit for a 6 ft wearer](design/nihok_suit_6ft.png)

`urdf2xacro.py` adds the xacro includes (`*.gazebo.xacro`: materials, lidar, IMU, joint states, the controllers
that hold the pose, the castor), drops Blender's placeholder material, colours the links from `urdf/colors.txt`,
and moves any meshes into `meshes/` as `package://` paths. It fixes every joint from `urdf/joints.txt`: axes along
x/y/z instead of Blender's diagonals, limits, efforts, velocities and damping, the wheels as continuous joints and
the castor fixed. `--base-link base_footprint` puts a massless root on the floor under the chest (KDL ignores a
root link's inertia). The xacro is overwritten each time, so hand edits go in the `*.gazebo.xacro` files,
`colors.txt` or `joints.txt`.

`check_urdf.py` lists what makes a robot collapse or explode in Gazebo (diagonal axes, effort or velocity 0,
wheels with limits, locked joints, root-link inertia, impossible or tiny inertias), the total mass and centre of
mass, and the torque each joint needs to hold the pose it spawns in.

In Gazebo each body joint has a `JointPositionController` (`urdf/control.gazebo.xacro`) holding it at 0, the
T-pose. Move one: `gz topic -t /nihok/n_neck_joint/cmd_pos -m gz.msgs.Double -p "data: 0.4"`.

## The world

`n_gazebo` opens `world/n_small_world.sdf` (`world:=my_world.sdf` for the empty plane): a 12 × 8 m building with a
Lab, a Workshop and a Store, a 1.5 m corridor, one loop, a dead end (the Store) and four 1.0 m doorways. It was built
in the Gazebo GUI and saved with "Save world as", no script: 63 static wall pieces and a few obstacles, all plain
shapes, nothing downloaded.

- `models/`: the wall pieces, `wall_1m` and `wall_half` (2.5 m high, 0.15 m thick), each with a north-south `_ns` copy
- `props/`: the obstacles, a 0.6 m box, a pillar (r 0.2 m, 2.5 m high) and a 0.6 m ball

The launch file adds both folders to `GZ_SIM_RESOURCE_PATH`, so they show up in the GUI's Resource Spawner too, and
spawns Nihok in the corridor by the Lab door, (1, 0.75) (`x:=`, `y:=`, `yaw:=` override it). Everything is static,
so with Nihok and its sensors it runs at 0.94-0.97 of real time.

### Nihok's home in a real neighbourhood, from OpenStreetMap

`world/n_handewadi.sdf` is about 1.2 × 1.2 km of Handewadi, Pune: 178 buildings and 103 roads from an OpenStreetMap
export, made by `scripts/osm_to_world.py` (plain Python, no dependencies), with the small world's building above
standing on an empty plot at (0, 0): Nihok's home.

    ngazebo world:=n_handewadi.sdf                     # Nihok at home, in the corridor (1, 0.75)
    ncombined world:=n_handewadi.sdf x:=-44 y:=35      # outside: /scan finds a neighbour's wall in RViz

The script projects latitude and longitude to metres around `--origin`, extrudes every building (its `height`, else
`building:levels` × 3 m, else two floors), lays roads as flat strips by their `highway=` width, clips everything to
the buildings plus 60 m, and writes OBJ meshes with normals: one visual mesh and one collision box per building.
`--home world/n_small_world.sdf` copies that world's wall pieces, obstacles and lights in at their own poses.
`--naive` writes a version with one model and mesh collision per building, to compare. With Nihok at home: boxes
0.77-0.85, meshes 0.71-0.75 of real time; outside, 1.00. Your own street:

    curl -o src/nihok_description/world/my_street.osm "https://api.openstreetmap.org/api/0.6/map?bbox=<left>,<bottom>,<right>,<top>"
    python3 src/nihok_description/scripts/osm_to_world.py src/nihok_description/world/my_street.osm --origin <lat>,<lon>

Map data © OpenStreetMap contributors, available under the Open Database Licence (ODbL 1.0):
https://www.openstreetmap.org/copyright (also in `world/handewadi/README.md`).

## Sensors: Nihok's chakra map

Each sensor sits on the chakra that suits it: the LiDAR on the crown (Sahasrara, S1E1.4), the cameras in the eyes
(Ajna, S1E1.5), the IMU at the navel (Manipura, near the centre of mass, S1E1.6).

### LiDAR on the crown

`urdf/lidar.gazebo.xacro` puts `n_lidar_link`, a 5 cm puck, on top of the head (0.293 m above the head link), where
no ray lands on Nihok's own body (on the right thigh, a quarter of them did). Pick the sensor when launching:

    ngazebo lidar:=2d       # default: one plane, 640 rays over ±80°, 0.08-10 m, 10 Hz      → /scan  (LaserScan)
    ngazebo lidar:=3d       # 16 rings × 1024 rays, ±15° × 360°, 0.3-30 m, 10 Hz          → /points (PointCloud2)
    ncombined lidar:=both   # the two together, in RViz

Both have 1 cm of gaussian noise. A `/points` cloud is 16 × 1024 points of 32 bytes (x, y, z, intensity, ring):
0.5 MB, ten times a second.

What arrives on `/points` (`ros2 topic echo --once --no-arr /points`):

| Field | Value | Meaning |
|---|---|---|
| `header.stamp`, `header.frame_id` | sim time, `n_lidar_link` | when the sweep was taken, and the frame the points are in |
| `height` × `width` | 16 × 1024 | an organised cloud: one row per ring (laser), one column per direction around |
| `fields` | x, y, z, intensity (float32 at 0, 4, 8, 16), ring (uint16 at 24) | what each point holds, and where in its bytes |
| `point_step`, `row_step` | 32, 32,768 bytes | one point, one ring (the gaps are padding) |
| `data` | 524,288 bytes | the points themselves |
| `is_dense` | false | rays that hit nothing are stored as ±inf, so not every point is real |

### Cameras in the eyes

`urdf/camera.gazebo.xacro` gives Nihok two eyes either side of the brow (Ajna): `n_left_eye_link` and
`n_right_eye_link` on the face of the head, 12 cm apart, 1.80 m above the floor. Each is a camera of 640 × 480 at
15 frames a second with a 60° field of view (a focal length of 554 px), and each has an optical frame under it
(z out of the lens, x right, y down), which is what the images are stamped with.

    ngazebo                                          # then, in another terminal:
    ros2 run rqt_image_view rqt_image_view /left/image_raw
    ros2 topic echo --once /left/camera_info --field k     # 554.26, 0, 320 / 0, 554.26, 240 / 0, 0, 1

| Topic | What |
|---|---|
| `/left/image_raw`, `/right/image_raw` | the pictures, through `ros_gz_image`'s image bridge |
| `/left/camera_info`, `/right/camera_info` | K (the focal length and the image centre), the image size |

### IMU at the navel

`urdf/imu.gazebo.xacro` puts the IMU at the navel (Manipura), on the chest at its centre of mass, 1.27 m up, where
it feels the whole body tilt and turn. 200 readings a second, with the noise and bias of a cheap MEMS chip; Gazebo's
true orientation is switched off, as on a real IMU: `/imu` holds acceleration and turn rate only.

    ngazebo                                          # then, in another terminal:
    ros2 topic echo /imu --field linear_acceleration # about 9.8 on z, standing still: gravity
    ros2 run rqt_plot rqt_plot /imu/angular_velocity/x /imu/linear_acceleration/y

## Episodes

Each episode of the YouTube series has a git tag with the code as it stood at the end of that episode.

| Episode | Tag | What it covers |
|---|---|---|
| S1E1 Meet Nihok | [`s1e1`](https://github.com/iampaulidrobo/nihok/tree/s1e1) | cubes in Blender → links, parenting (TF tree), joints and axes, collision shapes, URDF export with Phobos, RViz, a first look at Gazebo |
| S1E1.1 Simulation-ready model | [`s1e1.1`](https://github.com/iampaulidrobo/nihok/tree/s1e1.1) | Terminator layout, reading a URDF, URDF Studio, fixing the export (axes, limits, efforts) with joints.txt and urdf2xacro, the package and launch files, mass and inertia (a suit for a 6 ft wearer), collision shapes, joint controllers: it stands in Gazebo |
| S1E1.2 Building a small world | [`s1e1.2`](https://github.com/iampaulidrobo/nihok/tree/s1e1.2) | how a ROS 2 build works, what's in a world file, a floor plan, building it in the Gazebo GUI from wall pieces and plain shapes, Save world as, spawning in the corridor, `/scan` in the walls, the real time factor, the launch file node by node |
| S1E1.3 A real city from OpenStreetMap | [`s1e1.3`](https://github.com/iampaulidrobo/nihok/tree/s1e1.3) | how OpenStreetMap stores a place (nodes, ways, relations, tags), exporting an area, `osm_to_world.py`: projection, heights, roads, clipping, the world file and collision boxes, Nihok's home placed in the neighbourhood (`--home`, the spawn table), a crash from meshes without normals, boxes vs meshes, `/scan` outside, the launch file with RViz |
| S1E1.4 LiDAR | [`s1e1.4`](https://github.com/iampaulidrobo/nihok/tree/s1e1.4) | Nihok's chakra map, time of flight, inside a LiDAR, azimuth and elevation, 2D vs 3D, the LiDAR on the crown (`lidar:=2d\|3d\|both`, noise), LaserScan and PointCloud2 field by field, why a KD-tree, scan matching (ICP) |
| S1E1.5 Cameras in the eyes | [`s1e1.5`](https://github.com/iampaulidrobo/nihok/tree/s1e1.5) | the pinhole and K, lens distortion, two eyes and disparity, the optical frame, calibration and block matching, two cameras in the eyes, their images and camera_info |
| S1E1.6 IMU at the navel | [`s1e1.6`](https://github.com/iampaulidrobo/nihok/tree/s1e1.6) | inside an accelerometer and a gyroscope, noise, bias and drift, the complementary filter, the IMU at the navel, /imu standing and falling |

To try an episode's code: `git checkout s1e1.4` (or any tag), then the steps under "Run it".

## Licence

MIT, see [LICENSE](LICENSE).
