#!/bin/bash
# 주행 평가 전체: 조건마다 시뮬 + Nav2 를 새로 띄우고 run_nav.py 로 N회 → eval/results/nav_runs.csv
#   eval/run_all.sh                 # 전체 조건: 핵심 조건(목표 판정용) 20회, 나머지(노이즈 곡선용) 10회
#   RUNS=5 eval/run_all.sh clean    # 일부 조건만, 회수 지정
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/../../.." && pwd)"
RUNS_CORE="${RUNS:-20}"
RUNS_OTHER="${RUNS:-10}"
CORE=" clean baseline baseline_obstacle "   # 기획서 목표(노이즈 없음 ≥90%, 기준 노이즈 ≥80%) 판정용
RTF="${RTF:-2.0}"
LOGDIR="$HERE/results/logs"
mkdir -p "$LOGDIR"
source "$WS/install/setup.bash"   # (set -u 전에: ROS 설정 스크립트가 미정의 변수를 씀)
set -u
export TURTLEBOT3_MODEL=burger

# 기준 노이즈: LiDAR σ 0.03 m (LDS-01 거리 정확도 ±15 mm @≤0.5 m, ±5 % @0.5–3.5 m 사이),
#              오도메트리 배율 편향 2 % · 비례 잡음 2 % · 미끄러짐 0.01 rad/m
ODOM2="lin_scale_bias:=0.02 ang_scale_bias:=0.02 lin_noise:=0.02 ang_noise:=0.02 slip_yaw:=0.01"
ODOM5="lin_scale_bias:=0.05 ang_scale_bias:=0.05 lin_noise:=0.05 ang_noise:=0.05 slip_yaw:=0.02"
ODOM10="lin_scale_bias:=0.10 ang_scale_bias:=0.10 lin_noise:=0.10 ang_noise:=0.10 slip_yaw:=0.05"
declare -A COND=(
  [clean]=""
  [lidar_0.01]="lidar_stddev:=0.01"
  [lidar_0.03]="lidar_stddev:=0.03"
  [lidar_0.06]="lidar_stddev:=0.06"
  [lidar_0.10]="lidar_stddev:=0.10"
  [odom_2]="$ODOM2"
  [odom_5]="$ODOM5"
  [odom_10]="$ODOM10"
  [obstacle]="obstacle:=true"
  [baseline]="lidar_stddev:=0.03 $ODOM2"
  [baseline_obstacle]="lidar_stddev:=0.03 $ODOM2 obstacle:=true"
)
ORDER=(clean baseline baseline_obstacle lidar_0.01 lidar_0.03 lidar_0.06 lidar_0.10 odom_2 odom_5 odom_10 obstacle)
[ $# -gt 0 ] && ORDER=("$@")

for name in "${ORDER[@]}"; do
  args="${COND[$name]}"
  if [[ "$CORE" == *" $name "* ]]; then runs=$RUNS_CORE; else runs=$RUNS_OTHER; fi
  log="$LOGDIR/$name.launch.log"
  echo "=== $name ×$runs ($args) ==="
  setsid ros2 launch langnav_bringup nav.launch.py llm:=false rtf:="$RTF" noise_seed:=1 $args > "$log" 2>&1 < /dev/null &
  pgid=$!
  if ! timeout 180 bash -c "until grep -q 'lifecycle_manager_navigation.*Managed nodes are active' '$log'; do sleep 2; done"; then
    echo "  시작 실패 — $log 참고"
  else
    sleep 5
    python3 "$HERE/run_nav.py" --condition "$name" --runs "$runs" --seed 0 2>&1 | grep --line-buffered "^\[$name\]" | tee "$LOGDIR/$name.runs.log"
  fi
  kill -INT -- -"$pgid" 2>/dev/null
  sleep 8
  kill -9 -- -"$pgid" 2>/dev/null
  sleep 2
done
