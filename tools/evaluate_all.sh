#!/usr/bin/env bash
# Repeatable evaluation: 3 nominal runs per task + scenario checks + plots + summary.
# Usage: tools/evaluate_all.sh [out_dir]   (default evidence/)
set +u
WS=$(cd "$(dirname "$0")/.." && pwd); OUT=$(realpath -m "${1:-$WS/evidence}")
R="$OUT/runs"; mkdir -p "$R"
run() { "$WS/tools/run_eval.sh" "$R/$1" "${@:2}"; }
# team CAD robot (default variant) and the width-compliant proxy for comparison
for i in 1 2 3; do run task1_cad_$i task:=1 seed:=$i label:="task1 CAD $i"; done
for i in 1 2 3; do run task2_cad_$i task:=2 seed:=$i label:="task2 CAD $i"; done
for i in 1 2 3; do run task1_proxy_$i task:=1 variant:=proxy seed:=$i label:="task1 proxy $i"; done
for i in 1 2 3; do run task2_proxy_$i task:=2 variant:=proxy seed:=$i label:="task2 proxy $i"; done
run task2_obstacle1_moved_5.5 task:=2 obstacle_1_x:=5.5 label:="obstacle 1 moved to x=5.5"
run task2_obstacle2_removed  task:=2 obstacle_2_x:=none label:="obstacle 2 removed"
run task2_obstacle1_removed  task:=2 obstacle_1_x:=none label:="obstacle 1 removed"
run task2_fault_stale_left   task:=2 fault_stale_channel:=left fault_stale_after_x:=2.0 label:="left ultrasonic silent after x=2"
run task2_blocked_target     task:=2 extra_obstacles:=left@3.4 label:="left lane blocked at x=3.4"
source /opt/ros/jazzy/setup.bash; source "$WS/install/setup.bash"
ros2 run amr_sim plot_runs --task1 "$R"/task1_cad_* --task2 "$R"/task2_cad_* --out "$OUT/topdown_cad.png" \
  --label "team CAD robot (SolidWorks export, 0.40 m wide)"
ros2 run amr_sim plot_runs --task1 "$R"/task1_proxy_* --task2 "$R"/task2_proxy_* --out "$OUT/topdown_proxy.png"
ros2 run amr_sim plot_runs --task2 "$R"/task2_obstacle1_moved_5.5 "$R"/task2_obstacle2_removed --out "$OUT/topdown_scenarios.png" \
  --label "team CAD robot, scenario runs (moved / removed obstacle)"
python3 "$WS/tools/summarize.py" "$R" > "$OUT/summary.md"; cat "$OUT/summary.md"
