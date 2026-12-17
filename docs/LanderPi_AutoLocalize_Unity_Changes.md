# LanderPi 자동 위치 인식 — Unity 변경 내역

작성: 2026-12-17 · 작업 기간: 2026-12-15 ~ 12-16 (416호)

## 한 줄 요약

로봇을 손으로 들어 태그(AprilTag 36h11) 근처에 내려놓으면, 로봇이 스스로 알아채고 팔을 들어 돌면서 태그를 찾은 뒤 자기 위치를 확정한다. 그 위치는 RViz와 Unity에 자동으로 같이 반영된다.

Unity 쪽에서 한 일은 두 가지다.

1. 스크립트 **1개 추가** (`UnityGoalClick.cs`)
2. **씬 설정 정리**: Unity가 로봇에 명령을 보내지 않고 "보기만" 하도록 바꿈

위치를 찾는 일은 전부 로봇 쪽 프로그램(`tagpos.py`)이 한다. Unity는 로봇이 알려 주는 위치(`/tf`)를 그대로 보여 준다.

---

## 1. 새로 추가한 스크립트: `Assets/Scripts/UnityGoalClick.cs` (v4)

- **붙인 곳:** `rosmentor` (RosConnector가 있는 로봇 루트)
- **GUID:** `2c3e577e9a982fa4f9cbc48917114715` (`.meta` 같이 올림. 씬이 이 GUID로 스크립트를 찾음)

| 기능 | 조작 | 보내는 토픽 | 비고 |
|---|---|---|---|
| 목적지 보내기 | Game 화면에서 **Shift + 클릭** | `/goal_pose` | `Send To Robot`을 켰을 때만 실제 로봇이 움직인다. 현재는 **꺼 둠** (시연 안전) |
| 로봇 위치 알려 주기 | **Ctrl + 누른 채 끌기** (누른 곳 = 위치, 끈 방향 = 로봇 앞) | `/initialpose` | 태그 자동 인식 전에 쓰던 수동 방법. 지금은 거의 쓸 일 없음 |
| 연결 기다리기 | 자동 | — | RosConnector가 rosbridge에 붙을 때까지 기다렸다가 토픽 등록 (연결 순서 문제 방지) |
| AudioListener 정리 (v4) | 자동 (▶ 누를 때) | — | 씬에 AudioListener가 2개(`Camera`, `MinimapCamera`)라서 Unity가 **매 프레임 경고**를 찍었다. Editor.log가 170MB까지 쌓이고 Console이 999+가 됐다. 메인 카메라 것만 남기고 나머지를 끈다 |

**Inspector 값 (rosmentor → Unity Goal Click)**

| 항목 | 값 |
|---|---|
| Topic | `/goal_pose` |
| Map Origin | `MapOrigin` |
| Robot | `rosmentor` |
| Send To Robot | ☐ (꺼짐) |
| Allow Initial Pose | ☑ |
| Initial Pose Topic | `/initialpose` |

좌표 변환은 `RobotPoseSync.cs`와 똑같은 식을 거꾸로 쓴다. 지도 좌표 → Unity는 `localPos = (-y, 바닥, x)`이고, `MapOrigin.TransformPoint`로 바꾼다. 무작위 10,000개 좌표로 왕복 변환을 확인했고 오차는 0이었다.

---

## 2. 팀 저장소 최신본에서 가져온 스크립트 (내용 변경 없음)

노트북 프로젝트가 팀 저장소보다 예전 버전이라서, 아래 두 파일은 **이 저장소(12/14 기준)의 것을 그대로** 노트북에 넣었다. 저장소에서는 바꿀 것이 없다.

- `ArmJointSubscriber.cs`: 실제 로봇팔 서보 명령(`/ros_robot_controller/bus_servo/set_position`) → Unity 팔 회전
- `LanderPiNav2Bridge.cs`

---

## 3. 씬(`Assets/Scenes/Tbot3SampleEnv.unity`) 설정 변경

원칙: **로봇이 두뇌, Unity는 거울.** Unity에서 로봇에 속도·팔·시간 명령을 보내는 스크립트가 켜져 있으면, 로봇 자체 프로그램(Nav2, arm.py)과 명령이 부딪힌다. 그래서 다 끄고, 로봇 상태를 **받아서 보여 주는 것만** 켰다.

### rosmentor 컴포넌트

| 컴포넌트 | 상태 | 이유 |
|---|---|---|
| Urdf Robot | ☑ 켜짐 | 로봇 모델 |
| Ros Connector | ☑ 켜짐 | `ws://192.168.149.1:9090` (로봇 핫스팟 + rosbridge) |
| Robot Pose Sync | ☑ 켜짐 | `/tf`(map→odom→base_footprint)를 받아 Unity 로봇 위치 갱신. **Auto Locate On Start = ☐ 꺼짐**. 켜져 있으면 ▶ 할 때마다 로봇 위치를 처음부터 다시 찾게 해서 위치가 엉킨다 |
| Arm Joint Subscriber | ☑ 켜짐 | Direction Signs = `1, -1, -1, -1, 1`, Pivot 보정 ☐ |
| Unity Goal Click | ☑ 켜짐 | 위 1장 참고 (Send To Robot ☐) |
| Clock Publisher | ☐ 꺼짐 | Unity 시간을 `/clock`으로 보내면 실제 로봇 시간과 섞인다 |
| Cmd Vel Keyboard Publisher | ☐ 꺼짐 | 바퀴 명령 충돌 방지 |
| Arm Servo Publisher | ☐ 꺼짐 | 팔 명령 충돌 방지 (팔은 받기만) |
| Lander Pi Nav 2 Bridge | ☐ 꺼짐 | 목적지 보내기는 Unity Goal Click으로 대체 |
| Robot Body Blocker | ☐ 꺼짐 | 실제 로봇 위치를 그대로 따라가야 하므로 |
| Map Origin Calibrator | ☐ 꺼짐 | MapOrigin 보정은 끝났으므로 |

### 그 밖의 오브젝트

| 오브젝트 / 컴포넌트 | 설정 | 이유 |
|---|---|---|
| CameraRig → Twin Camera Controller | Mode = **Top Down** | 기본값 CCTV는 방 구석을 비춰서 로봇이 잘 안 보였다 |
| Camera → Camera Follow | ☐ 꺼짐 | Top Down 시점과 충돌 |
| **rosmentor 안 `lidar_frame` → Lidar Sensor** | **☐ 끄기 (권장, 아직 저장 안 됨)** | Unity 속 가짜 라이다를 실제 로봇의 `/scan`으로 0.2초마다 보낸다. 실제 라이다 값과 섞여서 로봇이 "주변이 90% 바뀌었다"고 착각한 원인으로 확인됨. 끄는 법: Hierarchy 검색에 `lidar_frame` → Inspector에서 Lidar Sensor 체크 해제 → Ctrl+S |

> 위 표는 2026-12-16 저장된 씬 파일과, Unity가 꺼질 때 만든 복구 파일(`_Recovery/0.unity`)을 직접 열어 확인한 값이다.

---

## 4. 실행 순서

1. 로봇을 홈 테이프 위에 놓고 켠다. 노트북 와이파이는 `HW-…`에 연결한다.
2. 로봇 도커 터미널 1개에서 `navstart`를 입력한다. 내비, RViz, rosbridge, 자동 위치 인식이 한 번에 켜진다(약 45초).
3. Unity에서 **▶**를 누른다. Console에 `[GoalClick]` 준비 메시지가 나온다.
4. 로봇을 들어 태그에서 1m 안쪽에 내려놓는다. 로봇이 스스로 위치를 찾고 Unity 로봇도 같은 자리로 이동한다.
5. 끝낼 때는 로봇에서 `navstop`, Unity에서 **■**를 누른다.

**Unity 로봇이 멈췄을 때:** 로봇에서 `unityre`(Unity 연결만 다시 켜기)를 입력한 뒤, Unity에서 ■ → ▶를 누른다. 로봇 쪽 rosbridge가 다시 켜지면 Unity는 자동으로 다시 붙지 않으므로, ▶를 다시 눌러야 한다.

---

## 5. 로봇 쪽 프로그램 (`ros2/landerpi_auto_localize/`)

| 파일 (로봇에서는 `~/shared/`에 둠) | 역할 |
|---|---|
| `tagpos.py` (tagpos-10) | 태그 인식(OpenCV ArUco, AprilTag 36h11), 위치 계산 → `/initialpose`. 흔들림 센서(IMU)로 들림·내려놓음 자동 감지(`tpwatch`). 손목 서보를 올려 카메라가 태그를 보게 함 |
| `twin.zsh` | `navstart` / `navstop` / `unityre` / `twinlog` 등 터미널 1개용 명령 |
| `tags.json`, `tagpose.json` | 로봇에서 `tplearn` / `tpcheck` 할 때 자동으로 만들어짐 (저장소에는 없음). 기억한 태그 위치(3번 태그 ≈ 지도 x 0.92, y 0.79), 태그가 보이는 손목 높이 |

**로봇에 설치:** 두 파일을 로봇 `/home/pi/docker/tmp/`(= 도커 안 `~/shared/`)에 복사한 뒤, 도커 안에서 한 번만 `grep -q twin.zsh ~/.zshrc || echo "source ~/shared/twin.zsh" >> ~/.zshrc` → `source ~/.zshrc`. 태그를 새로 붙였으면 로봇 위치가 맞는 상태에서 `tpcheck` → `tplearn`. (`tpcheck`/`tplearn`/`tpfind`는 각각 `python3 ~/shared/tagpos.py check`/`learn`/`find`의 단축 명령. 로봇 `~/.zshrc`에 alias로 등록돼 있음)

자세한 과정과 결과는 `docs/LanderPi_AutoLocalize_Report.pdf`를 참고한다.
