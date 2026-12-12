#!/bin/bash
#
# Rebuild the Stingray house Gazebo world + its cleaned map from the RTAB-Map keeper map.
#
#   assets/maps/stingray_house_src/rtabmap-20261211-study.{pgm,yaml}
#       2D map exported from keeper rtabmap-final-20261211-1034.db (rtabmap-export --map)
#   assets/maps/stingray_house_src/keeper_20261211-1034_poses.txt
#       where the REAL robot drove (rtabmap-export --poses), used for path carving
#
# Outputs (commit them after a rebuild):
#   assets/worlds/stingray_house.sdf          walls for ros2 launch articubot_one stingray_house_sim.launch.py
#   assets/worlds/stingray_house_walls.obj    the smooth wall mesh it references (--walls smooth)
#   assets/maps/stingray_house_map.{pgm,yaml} the same cleaned grid for Rviz (map_server_tf)
#   assets/maps/stingray_house_src/stingray_house_preview_4x.png
#       black kept walls, red path-carved, orange specks, magenta --erase'd, blue the real path,
#       green the smooth wall outlines
#
# Cleanup applied: path carving (cells inside Stormy's footprint along the real path),
# single-cell specks, and hand-picked transient clusters (--erase X,Y; small blobs only):
#   -2.14,0.49                              bogus 3-cell cluster in the Study
#   -2.11,-0.838 -2.01,-0.586 -2.37,-0.45   the desk chair (moved since mapping)
# To erase more: find the spot with Rviz "Publish Point" and add an --erase=X,Y line.
# Walls: --walls smooth = traced + simplified outlines extruded into one mesh (diagonal walls
# straight, not 5 cm stairs); drop that line to get the old one-box-per-cell-run walls.
#
set -e
PKG="$(cd "$(dirname "$(readlink -f "$0")")/.." && pwd)"
SRC="$PKG/assets/maps/stingray_house_src"

python3 "$PKG/scripts/map_to_gz_world.py" \
    "$SRC/rtabmap-20261211-study.yaml" "$PKG/assets/worlds/stingray_house.sdf" \
    --carve-poses "$SRC/keeper_20261211-1034_poses.txt" \
    --min-blob 2 \
    --erase=-2.14,0.49 \
    --erase=-2.11,-0.838 \
    --erase=-2.01,-0.586 \
    --erase=-2.37,-0.45 \
    --walls smooth \
    --preview "$SRC/stingray_house_preview_4x.png" \
    --out-map "$PKG/assets/maps/stingray_house_map"

echo "Rebuilt. If the package is installed with --symlink-install, new files need:"
echo "  cd ~/robot_ws && colcon build --symlink-install --packages-select articubot_one"
