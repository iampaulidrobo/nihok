# Nihok

A transformable humanoid robot, built in the open, one YouTube episode at a time.

Nihok is designed in Blender, turned into a URDF with Phobos, and brought to life in ROS 2 Jazzy with
RViz and Gazebo Harmonic.

## What's here

```
nihok_ws/                  this repo is the ROS 2 workspace
├── YT/                    the channel: season plan, and per episode its script, description and source files
├── docker/                ROS 2 Jazzy + Gazebo Harmonic container, and the shell setup (bashrc)
└── src/
    └── nihok_description/ the robot: URDF/xacro, Gazebo world, RViz config, sensor bridge, launch files
```

## Run it

You need Docker (and, for a GPU, the NVIDIA Container Toolkit). Everything else is in the container.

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

## Episodes

See [YT/README.md](YT/README.md).
