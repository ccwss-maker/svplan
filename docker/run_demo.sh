#!/bin/bash
# Headless closed-loop SVPLAN demo: Gazebo city world (gzserver under Xvfb), route_planning
# (A* + MINCO + CUDA swept-volume SDF optimisation) and control_mpc (OSQP MPC), driven by
# docker/demo_monitor.py which sends one goal and checks that the car reaches it.

source /opt/ros/humble/setup.bash
source /ws/install/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-45}
OUT=${OUT_DIR:-/tmp/svplan_demo}; mkdir -p "$OUT"
D=/ws/src/svplan/docker
SHARE=/ws/install/multi_axle_vehicle_model/share/multi_axle_vehicle_model

# Lidar load: the upstream gpu_ray is 3600 x 128 rays at 60 Hz, which software GL (Xvfb/llvmpipe)
# cannot render in real time. Defaults below keep the same FOV/range with fewer rays.
H=${LIDAR_H_SAMPLES:-900}; V=${LIDAR_V_SAMPLES:-32}; R=${LIDAR_RATE:-10}
X=$SHARE/xacro/laser-32.xacro
[ -f $X.orig ] || cp $X $X.orig
python3 - "$X.orig" "$X" "$H" "$V" "$R" <<'PY'
import re, sys
src, dst, h, v, r = sys.argv[1:]
s = open(src).read()
s = re.sub(r'(<horizontal>\s*<samples>)\d+', r'\g<1>' + h, s)
s = s.replace('<resolution>0.36</resolution>', '<resolution>1</resolution>')
s = re.sub(r'(<vertical>\s*<samples>)\d+', r'\g<1>' + v, s)
s = re.sub(r'<update_rate>[\d.]+</update_rate>', '<update_rate>%s</update_rate>' % r, s, count=1)
open(dst, 'w').write(s)
PY
echo "[demo] lidar: ${H}x${V} rays @ ${R} Hz (upstream 3600x128 @ 60 Hz)"
nvidia-smi --query-gpu=name,temperature.gpu,memory.used --format=csv,noheader 2>/dev/null \
  || echo "[demo] WARNING: no GPU visible; the SDF kernel needs CUDA"

Xvfb :99 -screen 0 1280x1024x24 >/dev/null 2>&1 &
XPID=$!
export DISPLAY=:99
sleep 2

ros2 launch $D/demo.launch.py > $OUT/sim.log 2>&1 &
SIM=$!
# as in the upstream README, start the planner/controller once the simulation is up: their TF
# listeners wait only 5 s for odom->laser_center at construction
timeout 300 bash -c 'until ros2 topic echo --once /odom nav_msgs/msg/Odometry >/dev/null 2>&1; do sleep 2; done'
sleep 5
ros2 run route_planning route_planning > $OUT/route_planning.log 2>&1 &
RP=$!
ros2 run control_mpc control_mpc > $OUT/control_mpc.log 2>&1 &
MPC=$!
sleep 5

python3 $D/demo_monitor.py
RC=$?

echo "---- route_planning (tail) ----"; grep -E 'Initial Optimized|ret:|Process took|swept area|Points$|ERROR|path' $OUT/route_planning.log | tail -n 20
echo "---- control_mpc (last outputs) ----"; grep -E 'Control output|Stop|Trajectory' $OUT/control_mpc.log | tail -n 5
kill -INT $MPC $RP $SIM 2>/dev/null; sleep 5
kill -9 $MPC $RP $SIM 2>/dev/null
pkill -9 -f gzserver 2>/dev/null; kill $XPID 2>/dev/null
exit $RC
