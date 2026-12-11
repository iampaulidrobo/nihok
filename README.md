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
| `n_gazebo.launch.py` | `ngazebo` | Gazebo only: world, robot, lidar/IMU/joint-state bridge |
| `n_combined.launch.py` | `ncombined` | Gazebo and RViz together (RViz shows the lidar scan) |

Each takes `model:=xacro` (default: colours, lidar, IMU, joint states) or `model:=urdf`
(the plain Blender export: no colours, no Gazebo plugins). The Gazebo ones also take `world:=` and `z:=` (spawn height).
`nb` builds the workspace and re-sources it.

Naming: launch files for Nihok start with `n_`; Pauli (the mobile form) will use `p_`.

## After a Blender export

Export from Phobos over `src/nihok_description/urdf/my_robot.urdf`, then rebuild the xacro the launch files load:

```bash
cd src/nihok_description
python3 scripts/urdf2xacro.py urdf/my_robot.urdf --out urdf/n_s_my_robot.urdf.xacro
```

It adds the xacro includes (`*.gazebo.xacro`: materials, lidar, IMU, joint states), drops Blender's placeholder
material, colours the links from `urdf/colors.txt`, and moves any meshes into `meshes/` as `package://` paths.
The xacro is overwritten each time, so hand edits go in the `*.gazebo.xacro` files or `colors.txt`.

## Episodes

Each episode of the YouTube series has a git tag with the code as it stood at the end of that episode.

| Episode | Tag | What it covers |
|---|---|---|
| S1E1 Meet Nihok | [`s1e1`](https://github.com/iampaulidrobo/nihok/tree/s1e1) | cubes in Blender → links, parenting (TF tree), joints and axes, collision shapes, URDF export with Phobos, RViz, a first look at Gazebo |

To try an episode's code: `git checkout s1e1`, then the steps under "Run it".

## Licence

MIT, see [LICENSE](LICENSE).
