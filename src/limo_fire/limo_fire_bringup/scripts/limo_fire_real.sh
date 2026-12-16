#!/bin/bash
# 실물 LIMO 한 번에 (로봇 바탕화면 "LIMO Fire 실물" 아이콘 · 로그인 때 자동): real.launch.xml — 센서·섀시·EKF, 지도 만들기, Nav2,
# YOLO·물체 지도, 임무 BT, 조준, 통합 뷰어. 통합본(이 저장소) 하나만 띄운다 — 다른 워크스페이스를 덧씌우지 않는다
# (2026-12-16: 옛 아이콘이 11-20 빌드를 덧씌워 누가 눌러도 옛 코드가 떴음). 인자는 그대로 넘김 (예: slam:=false map:=<지도 yaml>).
# 설치(로봇 한 번): limo_fire_bringup/README.md "로봇 바탕화면·자동 실행"
WS="$(cd "$(dirname "$(readlink -f "$0")")/../../../.." && pwd)"
if pgrep -f "ros2 launch limo_fire_bringup real.launch.xml" >/dev/null; then
  echo "이미 떠 있음 — 두 벌 띄우지 않음 (끄려면 그 창에서 Ctrl+C)"
  sleep 5
  exit 0
fi
LOG="$HOME/real_launch_$(date +%m%d_%H%M).log"
echo "통합본 $WS ($(git -C "$WS" log -1 --format='%h %ad' --date=format:'%m-%d %H:%M' 2>/dev/null)) · 로그 $LOG"
source "$WS/env.sh"
ros2 launch limo_fire_bringup real.launch.xml "$@" 2>&1 | tee "$LOG"
