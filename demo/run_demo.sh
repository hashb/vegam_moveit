#!/usr/bin/env bash
# Runs inside the demo container: Xvfb + RViz + move_group, records the screen
# while plan_demo.py plans and executes, and writes /out/demo_raw.mp4.
set -eo pipefail
W=${DEMO_WIDTH:-1600}; H=${DEMO_HEIGHT:-900}
RVIZ_W=${DEMO_RVIZ_WIDTH:-940}
PLOT_W=$((W - RVIZ_W))
export DEMO_PLOT_X="$RVIZ_W" DEMO_PLOT_Y=0 DEMO_PLOT_W="$PLOT_W" DEMO_PLOT_H="$H"
mkdir -p /out
source /opt/ros/jazzy/setup.bash
source /ws/install/setup.bash
set -u

Xvfb :99 -screen 0 "${W}x${H}x24" -nolisten tcp &
export DISPLAY=:99
for _ in $(seq 50); do xdpyinfo >/dev/null 2>&1 && break; sleep 0.2; done

ros2 launch /demo/demo.launch.py > /out/launch.log 2>&1 &
LAUNCH=$!

# Wait for both the RViz window and the synced profile plot window.
for _ in $(seq 120); do
  WIN=$(xdotool search --name "RViz" 2>/dev/null | head -1 || true)
  [ -n "$WIN" ] && break; sleep 1
done
[ -n "${WIN:-}" ] || { echo "RViz window never appeared"; tail -50 /out/launch.log; exit 1; }
for _ in $(seq 120); do
  PWIN=$(xdotool search --name "VegamProfilePanel" 2>/dev/null | head -1 || true)
  [ -n "$PWIN" ] && break; sleep 0.5
done
[ -n "${PWIN:-}" ] || { echo "VegamProfilePanel window never appeared"; tail -50 /out/launch.log; exit 1; }

xdotool windowmove "$WIN" 0 0 windowsize "$WIN" "$RVIZ_W" "$H"
xdotool windowmove "$PWIN" "$RVIZ_W" 0 windowsize "$PWIN" "$PLOT_W" "$H"
sleep "${DEMO_WARMUP:-8}"
# Re-apply layout after warmup in case RViz adjusted its geometry on startup.
xdotool windowmove "$WIN" 0 0 windowsize "$WIN" "$RVIZ_W" "$H"
xdotool windowmove "$PWIN" "$RVIZ_W" 0 windowsize "$PWIN" "$PLOT_W" "$H"
sleep 0.5
# Close the MotionPlanning dock widget that MoveIt's display plugin opens automatically.
[ -n "${DEMO_DOCK_CLOSE:-681 71}" ] && xdotool mousemove ${DEMO_DOCK_CLOSE:-681 71} click 1 mousemove "$W" "$H"
sleep 1

ffmpeg -y -loglevel error -f x11grab -draw_mouse 0 -video_size "${W}x${H}" -framerate 30 \
  -i :99 -c:v libx264 -preset veryfast -crf 18 -pix_fmt yuv420p /out/demo_raw.mp4 &
FF=$!
export DEMO_T0=$(date +%s.%N)

status=0
python3 /demo/plan_demo.py 2>&1 | tee /out/plan.log || status=$?
sleep 2
kill -INT "$FF"; wait "$FF" || true
grep -h "Vegam" /out/launch.log | tail -20 || true
kill -INT "$LAUNCH" 2>/dev/null || true
exit $status
