# langnav — 한국어 명령을 안전하게 목적지로 바꾸는 실내 이동 로봇 (ROS 2 · Gazebo)

[![ci](https://github.com/hyu07311/langnav/actions/workflows/ci.yml/badge.svg)](https://github.com/hyu07311/langnav/actions/workflows/ci.yml)

"301호 앞으로 가줘" 처럼 말하면 언어모델이 **장소 사전에 있는 이름만** 골라 `{"place", "action"}` 으로 바꾸고,
**C++ 검증 노드**가 형식 · 장소 · 금지 행동을 한 번 더 검사한 뒤 통과한 명령만 Nav2 목표로 보낸다.
"멈춰" 는 언어모델을 거치지 않고 키워드로 바로 정지한다.

`ROS 2 Humble` · `Gazebo 11` · `Nav2` · `slam_toolbox` · `C++17` · `Python` · `Claude (structured outputs)` — TurtleBot3 burger, turtlebot3_house 월드

```
"실습실로 가줘" ─▶ llm_parser ──{"place":"실습실","action":"go"}──▶ command_validator (C++) ──▶ Nav2 ──▶ 이동
                    │ (정지 키워드)                                     │ 거부 이유
                    └────────────── /langnav/stop ─────────────▶ 즉시 취소 └──▶ /langnav/feedback
```

## 설계

| 위험 | 막는 방법 |
|---|---|
| 언어모델이 없는 장소 · 좌표를 지어냄 | 좌표는 만들지 않음. 출력은 JSON 스키마로 강제, `place` 는 사전 이름 enum (+ `UNKNOWN`). 좌표는 검증 노드가 사전에서 가져옴 |
| 형식이 어긋난 출력 (다른 모델 · 게이트웨이 변경 등) | C++ 검증 노드가 엄격 JSON 파싱: 키가 정확히 `place`, `action` 두 개, 문자열, 중복 키 · 뒤에 붙은 글자 거부 |
| 출입 제한 구역 · 할 수 없는 행동 | 언어모델은 알아듣게 하되(`계단`, `open_door` …) 검증 노드가 이유와 함께 거부 → 사용자에게 되물음 |
| 정지가 늦음 | 정지 키워드는 언어모델을 거치지 않음 (지연 ≈ 0) |

장소 사전 · 출입 제한 · 금지 행동 · 정지 키워드는 [`places.yaml`](langnav_bringup/config/places.yaml) 하나에서 C++ 와 Python 이 같이 읽는다.

## 구성

| 패키지 | 내용 |
|---|---|
| `langnav_cpp` | `command_validator` (검증 → Nav2), 검증 로직 라이브러리 + gtest, `odom_noise` (오도메트리 오차 주입), `moving_obstacle` |
| `langnav_py` | `llm_parser` (정지 키워드 / Claude 해석), `cli` (터미널 대화), `explore` (자동 탐사 지도 작성) |
| `langnav_bringup` | 시뮬 · 지도 작성 · 전체 데모 런치, 장소 사전, Nav2 파라미터, 노이즈 모델 SDF, 지도 |

## 실행

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-turtlebot3-gazebo \
  ros-humble-turtlebot3-navigation2 ros-humble-slam-toolbox
pip install --user anthropic
cd ~/langnav_ws && colcon build --symlink-install && source install/setup.bash
export TURTLEBOT3_MODEL=burger

# 데모 (언어모델 인증: ANTHROPIC_API_KEY, 또는 호환 게이트웨이면 ANTHROPIC_BASE_URL + ANTHROPIC_AUTH_TOKEN)
ros2 launch langnav_bringup nav.launch.py gui:=true rviz:=true
ros2 run langnav_py cli          # 다른 터미널: "실습실로 가줘", "계단으로 가", "멈춰"

# 지도 다시 만들기 (월드 SDF → 정답 지도)
ros2 run langnav_py world_map --world src/langnav/langnav_bringup/worlds/house.world \
  --models src/langnav/langnav_bringup/models --out src/langnav/langnav_bringup/maps/house
# (참고) SLAM 으로 만들기: ros2 launch langnav_bringup mapping.launch.py  +  ros2 run langnav_py explore
```

## 테스트 (CI)

push 할 때마다 GitHub Actions(`.github/workflows/ci.yml`, ROS 2 Humble 컨테이너)가 돈다.

- C++ 검증기 단위 테스트 (gtest): 형식 오류 · 사전 밖 장소 · 금지 행동 · 정상 명령
- 해석 결과 재생 (`eval/replay_parse.py`): 해석 평가 때 기록한 LLM 출력 50개를 지금의 정지 키워드 검사와 C++ 검증기에 다시 넣어
  판정이 그대로인지 확인한다. API 를 부르지 않으므로 장소 사전이나 검증 규칙을 바꿨을 때의 회귀를 공짜로 잡는다.

시뮬레이션 주행 평가는 CI 에서 돌리지 않는다 (11개 조건 약 1시간 20분, `eval/run_all.sh`).

## 시뮬레이션 메모

- 지도는 SLAM 이 아니라 월드 SDF 의 충돌 형상에서 바로 만든다(`world_map`). 자동 탐사 SLAM 지도는 오도메트리 오차로
  월드와 0.7 m 가량 어긋났고, 노이즈 조건끼리 비교하려면 모든 조건이 같은 지도를 써야 하기 때문. 그래서 map 프레임 = Gazebo world 좌표.
- 원래 house 는 남쪽이 바깥으로 뚫려 있어 외벽 하나(`lobby_wall`)를 추가해 로봇 시작 구역을 '로비' 로 막았다.
- `turtlebot3_house` 의 가구 중 온라인 모델 DB 가 필요한 6개는 뺀 사본(`models/langnav_house`)을 쓴다 — 인터넷 없이 바로 뜨게.
- Gazebo diff-drive 는 참값 오도메트리를 `/odom_raw` 로 내고, `odom_noise` 가 오차를 넣어 `/odom` · TF 를 낸다 (오차 0 이면 참값).
- 정지 키워드는 부분 문자열로 검사하므로 안전 쪽으로 기운다 ("정지하지 말고…" 도 정지).
