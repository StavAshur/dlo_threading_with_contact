#!/bin/bash -l
# Static check of the rod-variant robot description. Run INSIDE the container (distrobox enter noetic), after
#   cd ~/catkin_ws && catkin build dlo_description dlo_moveit_config
# Only expands xacro files, validates the URDF and parses the launch files (roslaunch --nodes only LISTS the nodes,
# it does not start anything). Output goes to /tmp/dlo_check.
OUT=${TMPDIR:-/tmp}/dlo_check
mkdir -p "$OUT"

echo "== URDF with rod"
rosrun xacro xacro "$(rospack find dlo_description)/urdf/sda10f_rod.xacro" with_rod:=true ft_yaw_deg:=-135.0 > "$OUT/rod.urdf" 2> "$OUT/rod_urdf.err"
echo "xacro exit: $?"; head -5 "$OUT/rod_urdf.err"
check_urdf "$OUT/rod.urdf" 2>&1 | head -70

echo "== URDF without rod (with_rod:=false)"
rosrun xacro xacro "$(rospack find dlo_description)/urdf/sda10f_rod.xacro" with_rod:=false > "$OUT/norod.urdf" 2> "$OUT/norod_urdf.err"
echo "xacro exit: $?"; head -5 "$OUT/norod_urdf.err"
check_urdf "$OUT/norod.urdf" 2>&1 | head -3

echo "== SRDF with rod"
rosrun xacro xacro "$(rospack find dlo_moveit_config)/config/motoman_sda10f_rod.srdf.xacro" with_rod:=true > "$OUT/rod.srdf" 2> "$OUT/rod_srdf.err"
echo "xacro exit: $?"; head -5 "$OUT/rod_srdf.err"
echo "disable_collisions entries: $(grep -c disable_collisions "$OUT/rod.srdf")  (stock has 62)"
echo "groups: $(grep -c '<group ' "$OUT/rod.srdf")  (stock has 9)"
grep -n 'rod_\|chuck\|ft_sensor' "$OUT/rod.srdf"
echo "named state home (arm_left, radians; expect 1.5708 1.5708 -1.0472 -1.5708 1.5708 0 0):"
grep -A8 'group_state name="home"' "$OUT/rod.srdf" | grep -o 'value="[^"]*"'

echo "== tool joints (z offsets from arm_left_link_tool0)"
grep -A3 -E 'joint name="(rod_|ft_|chuck)' "$OUT/rod.urdf" | grep -E 'joint name|origin'

echo "== launch files parse (lists nodes only)"
roslaunch --nodes dlo_moveit_config demo.launch 2>&1 | tail -15
roslaunch --nodes dlo_moveit_config moveit_planning_execution.launch sim:=true 2>&1 | tail -15
