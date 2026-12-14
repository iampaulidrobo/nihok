#!/usr/bin/env bash
# Adds the "nihok" Terminator layout: one window, five tabs, two panes each, every pane already inside the
# Nihok ROS 2 container (docker/run.sh) with a one-line hint of what it's for. Then:  terminator -l nihok
#
#   docker/terminator/install.sh                 add it to ~/.config/terminator/config (backed up first)
#   docker/terminator/install.sh <config-file>   add it to another config file (e.g. to try it out)
#   NIHOK_IN_CONTAINER=1 … install.sh <file>     panes for a Terminator running inside the container (the studio)
#
# Only the "nihok" layout and the "nihok" profile are written; every other layout and setting is kept.
# Needs Terminator (sudo apt install terminator) and Docker; the container starts on first use.
set -euo pipefail
REPO="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
CONFIG="${1:-$HOME/.config/terminator/config}"
command -v terminator >/dev/null || echo "note: Terminator isn't installed yet: sudo apt install terminator"
mkdir -p "$(dirname "$CONFIG")"; touch "$CONFIG"
if [ -s "$CONFIG" ]; then cp "$CONFIG" "$CONFIG.bak-$(date +%F_%H%M%S)"; echo "backup: $CONFIG.bak-…"; fi

python3 - "$CONFIG" "$REPO" <<'EOF'
import os, sys, shlex
from configobj import ConfigObj
config, repo = sys.argv[1], sys.argv[2]

# tab → (left pane, right pane): a title and the hint printed when the pane opens
TABS = [
    ('Build', ('build', 'nb   # colcon build --symlink-install, then re-source'),
              ('logs',  'colcon test-result --verbose   # or: ls log/latest_build')),
    ('Sim',   ('gazebo', 'ngazebo   # Gazebo + Nihok  (world:=…  z:=…  model:=urdf)'),
              ('poses',  'gz topic -e -t /world/nihok/pose/info -n 1   # every link: position and orientation')),
    ('View',  ('rviz',   'nrviz   # RViz with a slider for every joint'),
              ('topics', 'ros2 topic list   # ros2 topic echo /joint_states')),
    ('Model', ('export', 'python3 src/nihok_description/scripts/check_urdf.py src/nihok_description/urdf/n_s_my_robot.urdf.xacro   # urdf2xacro.py after an export'),
              ('urdf',   'less src/nihok_description/urdf/n_s_my_robot.urdf.xacro')),
    ('Git',   ('git',    'git status   # git log --oneline'),
              ('shell',  'a free shell in the container')),
]

def pane(title, hint):
    run = shlex.quote(f'{repo}/docker/run.sh')                      # the path may have spaces
    if os.environ.get('NIHOK_IN_CONTAINER'):                         # already inside (the studio): just source ROS
        run = '/entrypoint.sh'
    shell = f"exec bash --rcfile {os.environ['NIHOK_RC']}" if os.environ.get('NIHOK_RC') else 'exec bash'
    inner = f"printf '\\033[1;33m[{title}]\\033[0m {hint}\\n'; {shell}"
    return f'{run} bash -c "{inner}" || {{ echo "Could not open the nihok container (see above). This is a host shell."; exec bash; }}'

c = ConfigObj(config, encoding='utf-8', write_empty_values=True)
c.setdefault('profiles', {}); c.setdefault('layouts', {})
c['profiles']['nihok'] = {
    'use_system_font': 'False', 'font': 'Ubuntu Mono 14',          # big enough to read in a video
    'background_color': '#0b1220', 'foreground_color': '#e6e9ee', 'cursor_color': '#ffb020',
    'scrollback_infinite': 'True', 'show_titlebar': 'True',
}
L = {'child0': {'type': 'Window', 'parent': '', 'order': '0', 'position': '0:0', 'maximised': 'True',
                'fullscreen': 'False', 'size': '1920, 1043', 'title': 'Nihok'},
     'child1': {'type': 'Notebook', 'parent': 'child0', 'order': '0', 'labels': [t[0] for t in TABS],
                'active_page': '0'}}
n = 2
for i, (tab, left, right) in enumerate(TABS):
    paned = f'child{n}'; n += 1
    L[paned] = {'type': 'HPaned', 'parent': 'child1', 'order': str(i), 'ratio': '0.5'}
    for j, (title, hint) in enumerate((left, right)):
        L[f'terminal{n}'] = {'type': 'Terminal', 'parent': paned, 'order': str(j), 'profile': 'nihok',
                             'title': title, 'command': pane(title, hint)}
        n += 1
c['layouts']['nihok'] = L
kb = c.setdefault('keybindings', {})                               # Alt+1 … Alt+5 jump to a tab, unless you use them
for i in range(1, len(TABS) + 1): kb.setdefault(f'switch_to_tab_{i}', f'<Alt>{i}')
c.write()
print(f'added the "nihok" layout and profile to {config}')
EOF
echo "open it with:  terminator -l nihok${1:+ -g $CONFIG}"
