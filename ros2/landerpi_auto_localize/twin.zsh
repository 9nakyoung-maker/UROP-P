# twin.zsh - navstart 한 번으로 내비 + RViz + Unity 연결(rosbridge) + 자동 위치 찾기(tpwatch)
# nav.zsh 다음에 불러와서 navstart / navstop 을 이 내용으로 바꿔 씀. (nav.zsh 의 다른 명령은 그대로)
_twin_kill() {
  pkill -f "tagpos.py watch" > /dev/null 2>&1
  pkill -f rosbridge_websocket > /dev/null 2>&1
  pkill -f rosapi_node > /dev/null 2>&1
}
_twin_bridge() {
  (nohup ros2 launch rosbridge_server rosbridge_websocket_launch.xml > /tmp/rosbridge.log 2>&1 &)
  local i=0
  while [ $i -lt 20 ] && ! grep -q "Rosbridge WebSocket server started" /tmp/rosbridge.log 2>/dev/null; do
    sleep 1; i=$((i+1))
  done
  if grep -q "Rosbridge WebSocket server started" /tmp/rosbridge.log 2>/dev/null; then
    echo "      Unity 연결 준비 완료 (포트 9090)"
  else
    echo "      [주의] Unity 연결이 아직 안 켜졌어요. 30초 뒤 unitylog 로 확인"
  fi
}
# Unity가 멈췄을 때: Unity 연결(rosbridge)만 다시 켜기. 내비·자동 위치 찾기는 그대로 둠
unityre() {
  pkill -f rosbridge_websocket > /dev/null 2>&1
  pkill -f rosapi_node > /dev/null 2>&1
  sleep 2
  _twin_bridge
  echo "이제 노트북 Unity에서 ■(멈춤) 누르고 ▶ 다시 누르세요."
}
navstop() {
  _twin_kill
  pkill -f rviz2 > /dev/null 2>&1
  pkill -f navigation.launch.py > /dev/null 2>&1
  sleep 3
  pkill -f component_container_isolated > /dev/null 2>&1
  sleep 2
  if pgrep -f "rviz2|navigation.launch.py|component_container_isolated|rosbridge_websocket|tagpos.py watch" > /dev/null; then
    pkill -9 -f "rviz2|navigation.launch.py|component_container_isolated|rosbridge_websocket|rosapi_node|tagpos.py watch" > /dev/null 2>&1
    sleep 1
  fi
  rm -f /tmp/tagpos_watch.pid
  echo "내비, RViz, Unity 연결, 자동 위치 찾기 모두 종료 완료"
}
navstart() {
  echo "[1/5] 기존 프로그램 정리 중..."
  ~/.stop_ros.sh > /dev/null 2>&1
  navstop > /dev/null
  echo "[2/5] 내비 켜는 중... (25초 기다려요)"
  (nohup ros2 launch navigation navigation.launch.py map:=416_nav > /tmp/nav.log 2>&1 &)
  sleep 25
  echo "[3/5] RViz 켜는 중..."
  (nohup rviz2 -d /home/ubuntu/ros2_ws/src/navigation/rviz/navigation_desktop.rviz > /tmp/rviz.log 2>&1 &)
  echo "[4/5] Unity 연결(rosbridge) 켜는 중..."
  _twin_bridge
  if ! ros2 topic list 2>/dev/null | grep -q "/ascamera/camera_publisher/rgb0/image"; then
    echo "      카메라가 꺼져 있어서 켜는 중..."
    (nohup ros2 launch peripherals depth_camera.launch.py > /tmp/cam.log 2>&1 &)
    sleep 8
  fi
  echo "[5/5] 자동 위치 찾기 켜는 중... (3초간 로봇 만지지 마세요)"
  ( (trap '' HUP; python3 -u ~/shared/tagpos.py watch 2>&1 | tee -p /tmp/tpwatch.log) & )
  sleep 6
  echo "완료! 이제 노트북 Unity에서 ▶ 누르세요."
  echo "로봇을 들어서 태그 근처에 내려놓으면 알아서 위치를 찾아요. 이 창에서 arm go home 등 그대로 쓰면 돼요."
  echo "끝낼 때는 navstop"
}
twinlog() { tail -n 30 /tmp/tpwatch.log; }
unitylog() { tail -n 20 /tmp/rosbridge.log; }
navcheck() {
  echo "== 바쁜 정도 (load average 첫 숫자가 4 이하면 정상) =="
  uptime
  echo "== 내비가 몇 개 켜졌나 (1이어야 정상) =="
  pgrep -fc navigation.launch.py
  echo "== Unity 연결(rosbridge) 몇 개 (1이어야 정상) =="
  pgrep -fc rosbridge_websocket
  echo "== 자동 위치 찾기 몇 개 (1이어야 정상) =="
  pgrep -fc "tagpos.py watch"
  echo "== 이름이 겹치는 프로그램 (아무것도 없어야 정상) =="
  ros2 node list 2>/dev/null | sort | uniq -d
}
