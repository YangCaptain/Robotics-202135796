# FinalProject — 시뮬레이션에서 실제 PCB 로봇까지: ROS 2 자율주행 통합

로봇 자율주행: 고수준 판단 및 저수준 제어 · 최종 프로젝트 · 202135796 양다빈

> 발표 팀: 202135796 양다빈, 202235006 곽우진 (2인 팀 발표)
> - 실제 로봇(파트 5): 3-Task 펌웨어 `main.cpp` 작성 양다빈 / USB(UART) 연결·teleop 실물 테스트 곽우진
>
> 발표 자료: [`docs/final_presentation.pptx`](docs/final_presentation.pptx) (시연 영상 5개 포함) · [`docs/final_presentation.pdf`](docs/final_presentation.pdf) (같은 내용, 영상은 정지 화면)
>
> 재생 방법: PowerPoint에서 **F5**로 슬라이드쇼를 시작하면 영상이 있는 장(4·7·8·12·13번)에 들어갈 때 영상이 **자동으로 재생**된다. 영상을 클릭하면 일시정지/다시 재생, 끝나면 **→ 키**로 다음 장. 수업 PC(리눅스)의 LibreOffice는 넣은 영상을 못 틀 수 있으므로 PowerPoint가 있는 컴퓨터로 발표하고, 안 되면 `docs/videos/`의 mp4를 따로 연다.

## 목차
1. [최종 프로젝트 개요](#1-최종-프로젝트-개요)
2. [실행 방법](#2-실행-방법)
3. [필수 의존성](#3-필수-의존성)
4. [이론적 배경](#4-이론적-배경)
5. [파트 1 — 프로젝트 #1: 저수준 장애물 회피](#5-파트-1--프로젝트-1-저수준-장애물-회피)
6. [파트 2 — `3_lidar` 탈출 기능 장애물 회피와 custom_world 맵핑](#6-파트-2--3_lidar-탈출-기능-장애물-회피와-custom_world-맵핑)
7. [파트 3 — narrow_world 4개 방 자율주행 (Costmap·MPPI 튜닝)](#7-파트-3--narrow_world-4개-방-자율주행-costmapmppi-튜닝)
8. [파트 4 — Behavior Tree (프로젝트 #2)](#8-파트-4--behavior-tree-프로젝트-2)
9. [파트 5 — 실제 로봇 하드웨어 자율주행](#9-파트-5--실제-로봇-하드웨어-자율주행)
10. [소스 코드 및 파일 세부 설명](#10-소스-코드-및-파일-세부-설명)
11. [결과 요약과 시연 영상](#11-결과-요약과-시연-영상)
12. [기타 참고 사항](#12-기타-참고-사항)

---

## 1. 최종 프로젝트 개요

Gazebo에서는 시뮬레이터가 TF·Odometry·LiDAR를 모두 만들어 준다. 실제 PCB 로봇에서는 이 데이터를 **ESP32가 엔코더와 LiDAR로 직접 계산해 ROS 2로 보내야 한다.** 이번 프로젝트는 그 경계를 설계하고, 시뮬레이션에서 튜닝한 Nav2 파이프라인을 실제 로봇에 그대로 올리는 것이 목표다.

핵심 설계는 **시뮬레이션도 실제 로봇과 같은 인터페이스로 돌린 것**이다. Gazebo에서는 `/scan`, `/odom`, `/clock` 토픽만 받고 TF는 받지 않는다. TF는 실제 로봇과 똑같이 `pcb_robot_state_publisher`(URDF)와 `odom_dynamic_tf`(`/odom` → TF)가 만든다. 그래서 narrow_world에서 검증한 `full_navigation.launch.py`와 `nav2_params.yaml`을 수정 없이 실제 로봇에도 쓰도록 했다. 바뀌는 것은 `/scan`, `/odom`을 Gazebo가 주느냐 ESP32가 주느냐뿐이다.

| 파트 | 내용 | 결과물 |
|---|---|---|
| 1 | 프로젝트 #1 저수준 장애물 회피 (ESP32 단독) | [`1_project1_algorithm.png`](docs/images/1_project1_algorithm.png), [`1_project1_drive.mp4`](docs/videos/1_project1_drive.mp4) |
| 2 | `3_lidar` 탈출 기능 장애물 회피 + custom_world 맵핑 | [`2_fsm_escape_oa.png`](docs/images/2_fsm_escape_oa.png), [`2_oa_mapping_custom_world.mp4`](docs/videos/2_oa_mapping_custom_world.mp4), `map/custom_map.*` |
| 3 | narrow_world 동서남북 4개 방 자율주행 | [`3_narrow_world_nav.mp4`](docs/videos/3_narrow_world_nav.mp4), `config/nav2_params.yaml` |
| 4 | Behavior Tree 복구 행동 (프로젝트 #2) | [`4_bt_nav_to.png`](docs/images/4_bt_nav_to.png), [`4_bt_recovery.mp4`](docs/videos/4_bt_recovery.mp4), `behavior_trees/nav_to.xml` |
| 5 | 실제 로봇 맵핑·자율주행, ROS2–MCU 파이프라인 | [`5_ros2_mcu_pipeline.png`](docs/images/5_ros2_mcu_pipeline.png), `firmware/esp32/main/main.cpp`, [`5_real_robot_drive.mp4`](docs/videos/5_real_robot_drive.mp4) (맵핑·자율주행은 시간 부족으로 못 함, 9.3절) |

### 시스템 구조

![ROS2-MCU pipeline](docs/images/5_ros2_mcu_pipeline.png)

---

## 2. 실행 방법

코드는 모든 파일을 `~/robot_navigation/colcon_ws` 아래에서 찾는다. launch 파일은 `get_package_share_directory()`와 `os.path.expanduser('~')`로 경로를 만들기 때문에 사용자 이름이 달라도 그대로 동작한다.

### 2.1 설치 (git clone → cp → build)

```bash
cd ~
git clone https://github.com/YangCaptain/Robotics-202135796.git
FP=~/Robotics-202135796/FinalProject/robot_navigation

# 1) ROS 2 패키지
mkdir -p ~/robot_navigation/colcon_ws/src
cp -r $FP/colcon_ws/src/final_project ~/robot_navigation/colcon_ws/src/

# 2) launch 가 읽는 위치로 BT / 지도 / RViz 설정 복사
mkdir -p ~/robot_navigation/colcon_ws/{behavior_trees,map,rviz}
cp $FP/colcon_ws/behavior_trees/nav_to.xml     ~/robot_navigation/colcon_ws/behavior_trees/
cp $FP/colcon_ws/map/*.yaml $FP/colcon_ws/map/*.pgm ~/robot_navigation/colcon_ws/map/
cp $FP/colcon_ws/rviz/final_config.rviz        ~/robot_navigation/colcon_ws/rviz/

# 3) (선택) 시뮬레이션 재현용 파일, 펌웨어, 스크립트
cp -r $FP/colcon_ws/sim ~/robot_navigation/colcon_ws/
cp -r $FP/firmware $FP/scripts ~/robot_navigation/

# 4) 빌드
cd ~/robot_navigation/colcon_ws
colcon build --symlink-install --packages-select final_project
source install/setup.bash
```

| 파일 | 복사 위치 | 읽는 곳 |
|---|---|---|
| `nav_to.xml` | `~/robot_navigation/colcon_ws/behavior_trees/` | `full_navigation.launch.py`의 `bt_xml` 인자 기본값 → `RewrittenYaml`로 `bt_navigator.default_nav_to_pose_bt_xml`을 덮어씀 |
| `narrow_map.yaml`, `custom_map.yaml` (`final_map.yaml`은 실물 맵핑 후 생성) | `~/robot_navigation/colcon_ws/map/` | `map` 인자 (기본값 `final_map.yaml`) |
| `final_config.rviz` | `~/robot_navigation/colcon_ws/rviz/` | `rviz_config` 인자 |

### 2.2 실제 로봇 — 펌웨어 빌드·플래시 (수업가이드 65~66번)

```bash
idfsh
cd ~/robot_navigation/firmware/esp32
idf.py menuconfig                # micro-ROS Settings → WiFi Configuration → WiFi Password 입력,
                                 #   micro-ROS Agent IP = 이 PC의 IP (hostname -I)
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

- 제출한 `sdkconfig`에는 수업 장소 Wi-Fi SSID(`Hancom_AI_Lab`), WLAN interface, Agent Port 8888, FreeRTOS tick 1ms(`CONFIG_FREERTOS_HZ=1000`)가 들어 있다. 비밀번호는 지웠으므로(9.5절) menuconfig에서 비밀번호와 Agent IP만 입력하면 된다.
- `sdkconfig`가 없는 상태에서 처음부터 만들 때는 `idf.py set-target esp32`를 먼저 한다. 이때 `sdkconfig.defaults`의 값이 들어간다. (`sdkconfig`가 있을 때 `set-target`을 하면 새로 만들어지므로 하지 않는다.)
- 모니터에 `micro-ROS ready (domain 15, time sync ok)`와 2초마다 `odom x=... | lidar pkt=... scans=...`가 나오면 정상이다.
- Agent가 아직 없으면 `waiting for micro-ROS agent`를 출력하며 기다린다. 리셋 버튼을 누를 필요가 없다.

### 2.3 실제 로봇 — 맵핑 (`final_map`)

```bash
# 터미널 1: Agent + TF + slam_toolbox + Nav2 + RViz 를 한 번에
ros2 launch final_project full_navigation.launch.py slam:=True

# 터미널 2: 키보드로 운전 (또는 RViz 의 Nav2 Goal 로 빈 공간을 찍으며 탐색)
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# 터미널 3: 다 그렸으면 저장
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/final_map
```

- `slam:=True`이면 AMCL 대신 slam_toolbox가 `map→odom`을 만든다. 이때는 AMCL이 없어서 내 BT(`nav_to.xml`)의 `ReinitializeGlobalLocalization`(AMCL 서비스)을 불러올 수 없다. 그래서 `nav_bringup_final`이 **맵핑 중에는 Nav2 기본 BT**(`navigate_to_pose_w_replanning_and_recovery.xml`)를 자동으로 쓴다. 시뮬레이션에서 처음 시험했을 때 이 문제로 `bt_navigator`가 활성화되지 않아 찾아냈다.
- Nav2 Goal로 탐색할 때 목표는 **이미 지도에 그려진 범위 안**에 찍어야 한다. 바깥을 찍으면 `GOAL_OUTSIDE_MAP`(204)로 바로 실패한다(시뮬레이션에서 확인).
- slam_toolbox의 지도 원점은 맵핑을 시작한 위치다. 자율주행 때 같은 자리·같은 방향에서 시작하면 AMCL 초기 위치 (0, 0, 0)이 그대로 맞는다.

### 2.4 실제 로봇 — 자율주행

```bash
ros2 launch final_project full_navigation.launch.py
```

- 이 한 줄이 micro-ROS Agent(UDP 8888), `pcb_robot_state_publisher`, `odom_dynamic_tf`, map_server + AMCL, Nav2(`nav_to.xml`), RViz2(`final_config.rviz`)를 모두 띄운다.
- AMCL은 시작할 때 초기 위치 (0, 0, 0)으로 설정된다(`set_initial_pose: true`). 로봇을 맵핑을 시작한 자리에 같은 방향으로 놓고 켜면 2D Pose Estimate 없이 바로 Goal을 줄 수 있다. 다른 곳에서 시작하면 RViz에서 2D Pose Estimate를 찍는다.
- 자주 쓰는 인자: `map:=<yaml>`, `use_agent:=false`(Agent를 따로 띄울 때), `use_rviz:=false`.

### 2.5 시뮬레이션 재현 (파트 2·3)

```bash
# 파트 3: narrow_world (스폰 0,0) — 실제 로봇과 같은 파이프라인
ros2 launch ~/robot_navigation/colcon_ws/sim/sim_world.launch.py world:=narrow gui:=true
ros2 launch final_project full_navigation.launch.py use_sim_time:=true use_agent:=false \
    map:=$HOME/robot_navigation/colcon_ws/map/narrow_map.yaml

# 파트 2: custom_world 에서 3_lidar 장애물 회피로 맵핑 (수업 패키지 6_gazebo, 8_custom_config, 3_lidar 사용)
ros2 launch 6_gazebo my_world.launch.py
ros2 launch 8_custom_config online_async_custom.launch.py
ros2 run 3_lidar simple_yaw_escape_oa
ros2 run nav2_map_server map_saver_cli -f ~/robot_navigation/colcon_ws/map/custom_map
```

---

## 3. 필수 의존성

| 구분 | 내용 |
|---|---|
| OS / ROS | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (`ros-jazzy-ros-gz`) |
| ROS 패키지 | `nav2_bringup`, `navigation2`, `slam_toolbox`, `robot_state_publisher`, `rviz2`, `tf2_ros`, `teleop_twist_keyboard`, `turtlebot3_gazebo`(시뮬레이션 모델) |
| micro-ROS | `micro_ros_agent` (수업가이드 59번: `micro_ros_setup`으로 빌드). 없으면 `full_navigation`이 Agent만 건너뛰고 안내 메시지를 출력한다 |
| 펌웨어 | ESP-IDF v5.5.5 (`idfsh`), `micro-ros/micro_ros_espidf_component` 24.0.0 (`idf_component.yml`, `dependencies.lock`) |
| 하드웨어 | 수업 PCB 로봇 (ESP32, 4WD DC 모터 + 엔코더, LD06 계열 LiDAR) |

---

## 4. 이론적 배경

### 4.1 TF 트리: 누가 어떤 변환을 만드는가

```
map ──(AMCL 또는 slam_toolbox)──▶ odom ──(odom_dynamic_tf ← ESP32 /odom)──▶ base_footprint
    ──(robot_state_publisher, URDF 고정)──▶ base_link ──▶ base_scan
```

| 변환 | 의미 | Gazebo | 실제 로봇 (이번 설계) |
|---|---|---|---|
| `base_footprint→base_link→base_scan` | 로봇 몸체 치수 (고정) | TB3 URDF | `pcb_robot.urdf` (R 3.25cm, LiDAR (6.4, 0, 6.42)cm) |
| `odom→base_footprint` | 바퀴로 잰 이동량 (연속적이지만 누적 오차) | DiffDrive 플러그인 | ESP32 엔코더 오도메트리 → `/odom` → `odom_dynamic_tf` |
| `map→odom` | 지도 기준 보정 (불연속이지만 오차가 쌓이지 않음) | AMCL | AMCL (맵핑 때는 slam_toolbox) |

- `map→odom`을 따로 두는 이유: AMCL이 위치를 보정할 때 로봇 위치가 순간 이동하더라도 `odom` 프레임의 로컬 제어(Local Costmap, MPPI)는 부드러운 오도메트리를 그대로 쓸 수 있다.
- Nav2는 `/scan`의 시각에 맞는 TF를 찾아 스캔을 지도에 찍는다. 그래서 ESP32가 찍는 시각(stamp)이 PC 시간과 같아야 한다 → 펌웨어에서 Agent와 시간 동기화(`rmw_uros_sync_session`).

### 4.2 차동 구동 오도메트리

좌·우 바퀴 이동 거리 $d_L, d_R$ (앞뒤 바퀴 평균), 바퀴 간격 $L$:

$$d = \frac{d_R + d_L}{2},\qquad \Delta\theta = \frac{d_R - d_L}{L}$$
$$x \mathrel{+}= d\cos\!\left(\theta + \tfrac{\Delta\theta}{2}\right),\quad y \mathrel{+}= d\sin\!\left(\theta + \tfrac{\Delta\theta}{2}\right),\quad \theta \mathrel{+}= \Delta\theta$$

- 바퀴 거리 = 엔코더 count × $2\pi R$ / (2083 pulse × 4). 4체배(A/B 상승·하강 에지 모두)로 1회전 8332 count, 1 count ≈ 0.025 mm.
- 4륜 스키드 스티어는 회전할 때 바퀴가 옆으로 미끄러져 실제 회전량이 계산보다 작다. 그래서 유효 바퀴 간격 $L_{eff} = L \times$ `TRACK_SCALE`로 보정한다(9.4절).

### 4.3 Costmap
- **Static Layer**: 지도(`/map`)의 벽. **Obstacle/Voxel Layer**: LiDAR로 새로 본 장애물을 찍고(marking), 빔이 지나간 칸은 지운다(clearing).
- **Inflation Layer**: 장애물에서 멀어질수록 비용이 줄어드는 영역. $cost = 252 \cdot e^{-k(d - r_{in})}$ ($k$ = `cost_scaling_factor`, $r_{in}$ = 로봇 내접 반경). $d \le r_{in}$이면 253(INSCRIBED) = 로봇 중심이 들어가면 무조건 충돌.
- **Global Costmap**(map 프레임, 지도 전체) → Planner가 경로를 찾는 데 쓴다. **Local Costmap**(odom 프레임, 로봇 주변 3×3m 롤링 윈도우) → Controller가 충돌을 피하며 경로를 따라가는 데 쓴다.

### 4.4 MPPI (Model Predictive Path Integral)
- 현재 속도 주변에서 무작위 속도열 2000개를 뽑아 2.8초(56 step × 0.05s) 앞까지 궤적을 시뮬레이션한다.
- 각 궤적을 여러 **critic**으로 채점하고, 비용이 낮을수록 큰 가중치($e^{-cost/\lambda}$)로 평균해 최적 제어를 만든다.
- critic 하나하나보다 **가중치의 균형**이 행동을 결정한다(7.4절).

### 4.5 FreeRTOS 실시간 Task
- 우선순위가 높은 task가 준비되면 낮은 task를 즉시 선점한다(preemptive). ESP32는 코어 2개라 task를 코어에 고정(pin)할 수 있다.
- 주기 task는 `vTaskDelayUntil`로 "이전 깨어난 시각 + 주기"에 깨어나 주기가 밀리지 않는다.
- task 사이 공유 데이터는 `portMUX` 스핀락 임계구역으로 보호한다(두 코어가 동시에 접근하므로 일반 인터럽트 차단만으로는 부족).

---

## 5. 파트 1 — 프로젝트 #1: 저수준 장애물 회피

![Project01 algorithm](docs/images/1_project1_algorithm.png)

- ESP32 단독(Arduino)으로 LiDAR 정면 60°(라이다 각도 150°~210°)를 10° 슬롯 6개로 나눠 평균 거리를 잰다.
- 정면 250mm 이내 장애물을 보면, 정면 스캔이 끝난 뒤 좌·우 평균을 비교해 **넓은 쪽으로 제자리 회전**하고, 400mm 이내 장애물이 300ms 동안 안 보이면 다시 직진한다(히스테리시스).
- 한계: 후진이 없어 막다른 곳에서 회전만 반복할 수 있다 → 파트 2에서 BACKUP 상태로 보완.
- 시연 영상: [`1_project1_drive.mp4`](docs/videos/1_project1_drive.mp4) (자세한 내용은 `Project01/README.md`)

---

## 6. 파트 2 — `3_lidar` 탈출 기능 장애물 회피와 custom_world 맵핑

### 6.1 FSM

![FSM](docs/images/2_fsm_escape_oa.png)

| 상태 | 출력 | 다음 상태로 가는 조건 |
|---|---|---|
| **MOVE** | 직진 0.2 m/s | 정면 ±30° 최소거리 > 0.25m → MOVE 유지(`turn_count = 0`). 막히면 → TURN. 단, **뒤가 비어 있고(0.20m 초과) 정면이 0.15m 미만이거나 회전을 6번 연속 했으면** → BACKUP |
| **TURN** | 제자리 회전 ±0.5 rad/s | 목표 yaw(현재 ± 30°, 넓은 쪽)와 차이 ≤ 0.05 rad → MOVE |
| **BACKUP** | 후진 −0.1 m/s | 1초가 지나거나 뒤가 0.20m 이내로 막히면 → TURN(넓은 쪽) |

- **회전을 yaw 피드백으로 끝낸다.** `/odom`의 yaw로 정확히 30°씩 돈다. 시간 기반 회전과 달리 회전 속도가 변해도 각도가 일정하다.
- **회전 방향은 넓은 쪽**: 왼쪽(0~30°) 평균과 오른쪽(330~359°) 평균 중 큰 쪽.
- **탈출 기제(BACKUP)**: 두 가지 경우에 후진한다. ① 0.15m 이내로 너무 가까워 제자리 회전하면 몸체가 부딪힐 때, ② 30°씩 6번(=180°) 돌아도 앞이 안 열릴 때(코너·막다른 곳). 후진 전 **후방 ±30°가 비었는지 확인**해서 뒤로 박지 않는다.
- `turn_count`는 MOVE에서 앞이 열리면 0으로 돌아간다. 연속으로 막힌 횟수만 세기 위해서다.

### 6.2 코드 리뷰 (`261128/simple_yaw_escape_oa.py`)
- `scan_callback`이 /scan마다 한 번 상태를 평가하고 `TwistStamped` 하나를 발행한다(이벤트 기반 FSM, 별도 타이머 없음).
- `inf`/`nan`은 `math.isfinite`로 거르고, 한쪽 값이 모두 없으면 `inf`(= 열려 있음)로 본다.
- 상태 전이 함수 `start_turn()`, `start_backup()`이 전이 시점의 부수효과(목표 yaw 계산, `turn_count`, 타이머 시작)를 한곳에 모은다.
- 개선할 점: 스캔 인덱스를 각도로 가정(360개)한다. 실제 로봇처럼 샘플 수가 다르면 `angle_increment`로 인덱스를 계산해야 한다.

### 6.3 custom_world 맵핑
- 구성: `custom_world.world` + TurtleBot3 (−2.0, −0.5) 스폰 + `slam_toolbox` online async (내 `8_custom_config/mapper_params_online_async.yaml`) + `simple_yaw_escape_oa`.
- 사람이 조종하지 않고 장애물 회피 노드만으로 돌아다니며 지도를 그렸다. 결과 지도: `map/custom_map.pgm`
- 시연 영상: [`2_oa_mapping_custom_world.mp4`](docs/videos/2_oa_mapping_custom_world.mp4) — 오른쪽 위에 `/cmd_vel`로 판정한 현재 상태(MOVE/TURN/BACKUP)를 표시했다.

![custom_map](docs/images/2_custom_map_oa.png)

**결과 분석** (300초 주행, TURN 156회, BACKUP 17회)
- 외곽 벽, 왼쪽 가벽, 오른쪽 원기둥까지 지도 전체의 윤곽이 그려졌다. 장애물 회피 노드만으로 맵핑할 수 있음을 확인했다.
- 오도메트리 오차를 따로 기록했다(Gazebo 실제 위치와 `/odom` 비교). 300초 동안 위치 오차 0.03m 이하였으므로, 지도의 번짐과 잡음은 오도메트리가 아니라 **제자리 회전이 많을 때의 스캔 매칭 오차**에서 왔다. 30°씩 회전할 때마다 스캔이 들어오는데 시뮬레이션 LiDAR(3.5m)로는 넓은 곳에서 벽이 조금밖에 안 보여 매칭이 흔들린다.
- **한계 — 국소 최소점(local minimum)**: 약 180초부터 끝까지 왼쪽 위 코너 (−2.15, 2.1) 근처에서 TURN→BACKUP→TURN을 반복하며 빠져나오지 못했다. BACKUP은 1초(10cm)만 물러나고 다시 30°씩 도는데, 코너 안에서는 그 정도로 앞이 0.25m 넘게 열리지 않아 같은 자리를 맴도는 것으로 보인다. 기억(방문 기록)이 없는 반응형 FSM의 근본적인 한계이며, 그래서 지도 기반의 Nav2(파트 3)가 필요하다.
- 같은 조건의 첫 녹화에서는 지도가 일부 회전된 채로 겹쳐 그려졌다(스캔 매칭 실패). 녹화(RViz 소프트웨어 렌더링 + ffmpeg)로 CPU가 부족했던 것도 원인으로 보인다. 같은 노드라도 SLAM 결과는 주행 경로에 따라 달라진다.
- slam_toolbox의 map 원점은 **출발 위치**(월드 (−2.0, −0.5))다. 그래서 이 지도는 제공된 원본 지도와 원점이 다르다.

---

## 7. 파트 3 — narrow_world 4개 방 자율주행 (Costmap·MPPI 튜닝)

### 7.1 환경 분석
`narrow_world.world`를 읽어 방마다 통과해야 하는 가장 좁은 곳을 먼저 계산했다. 로봇 폭은 0.171m(바퀴 바깥 끝 기준)다.

| 방 | 통로 | 장애물 | 가장 좁은 곳 |
|---|---|---|---|
| 북 (+x) | 폭 0.75m | 상자 0.35m 두 개가 (2.8, ±0.33) | **상자 사이 0.31m** (양옆 여유 7cm) |
| 동 (−y) | 폭 1.25m | 원기둥 r=0.28 네 개가 좌우 번갈아 (슬라럼) | 원기둥–벽 0.9m |
| 남 (−x) | 폭 1.0m | 없음 | 1.0m |
| 서 (+y) | 폭 1.5m | 원기둥 r=0.15 (0, 4.1) | 기둥–벽 0.6m |

- 제공된 `narrow_map`에는 벽만 있고 장애물은 없다 → 장애물은 주행 중 LiDAR로 Obstacle Layer가 찍어야 한다.
- 지도는 실제 월드보다 x, y 모두 약 5cm 밀려 있고, 벽이 두껍게 그려져 통로가 약 10cm 좁다. AMCL이 지도 기준으로 위치를 맞추므로 주행에는 문제가 없었다.

### 7.2 첫 실험에서 찾은 문제
| 실험 | 증상 | 원인 → 해결 |
|---|---|---|
| t1 | 출발점에서 전혀 움직이지 못함 (복구 18회) | 시뮬레이션 LiDAR를 PCB 위치로 옮기며 센서만 옮겨, 센서가 자기 LiDAR 몸체를 0.12m 앞 장애물로 봄 → LiDAR 링크 전체를 옮김 |
| t2 | 북쪽 상자 앞 (2.35, 0)에서 "Failed to create plan" 반복 | Global Costmap을 찍어 보니 상자 사이에 지나갈 수 있는 칸이 **한 줄(5cm)** 뿐. Nav2 기본 `footprint_padding` 0.01m 때문에 내접 반경이 0.10m가 되어 상자에서 10cm 떨어진 칸까지 INSCRIBED(충돌)로 처리됨. 센서 잡음으로 그 한 줄이 막히면 경로가 사라짐 |
| t3 | 4개 방 모두 성공 | footprint를 실측값으로, `footprint_padding: 0.0` |

t2 때 북쪽 틈의 Global Costmap (OccupancyGrid 값, 99 = INSCRIBED, 100 = LETHAL):
```
y=+0.162   100 100 100 ...   ← 상자 모서리
y=+0.112    99  99  99 ...
y=+0.062    99  99  99 ...
y=+0.012    80  80  80 ...   ← 지나갈 수 있는 유일한 줄
y=-0.038    99  99  99 ...
y=-0.138   100 100 100 ...   ← 반대쪽 상자
```

### 7.3 Costmap 튜닝 — Local과 Global을 다르게 둔 이유

| 파라미터 | Global | Local | 이유 |
|---|---|---|---|
| `footprint` | ±0.115 × ±0.088 | 같음 | URDF 실측: 바퀴 바깥 끝 x ±0.114, y ±0.0855 + 여유 2.5mm. 원형(`robot_radius`)으로 두면 길쭉한 로봇이 0.31m 틈을 못 지나간다 |
| `footprint_padding` | 0.0 | 0.0 | 기본 0.01은 틈 양쪽에서 1칸씩 먹는다 (7.2절) |
| 프레임 / 크기 | map, 지도 전체 | odom, 3×3m 롤링 | Global은 어디로 갈지(경로), Local은 지금 어떻게 움직일지(충돌 회피) |
| 갱신 주기 | 1 Hz | 5 Hz | 경로는 BT가 1Hz로 재계획. Local은 MPPI(20Hz)가 최신 장애물을 봐야 함 |
| 레이어 | static + obstacle + inflation | voxel + inflation | Local은 지도 없이 센서만 → 지도 오차(5cm 밀림)와 무관하게 실제 장애물 기준으로 움직임 |
| `inflation_radius` | **0.45** | **0.25** | 아래 설명 |
| `cost_scaling_factor` | **4.0** (완만) | **8.0** (가파름) | 아래 설명 |

- **Global = 완만하고 넓게**: 통로 전체에 비용 경사가 생겨 NavFn이 **통로 한가운데로 경로를 그린다.** 북쪽 틈에서도 가운데 줄이 비용이 가장 낮아 경로가 틈 중앙을 지난다. 경로가 가운데로 나면 Local Controller는 그 경로를 따라가기만 하면 된다.
- **Local = 가파르고 좁게**: 장애물 바로 옆에서만 비용이 크다. Local도 0.45/4.0으로 두면 0.75m 북쪽 통로 전체가 높은 비용이 되어 MPPI의 CostCritic이 어느 궤적이든 큰 벌점을 주고, 틈에 들어가는 궤적을 거부해 "Failed to make progress"가 난다. 가파르게 두면 틈 중앙 궤적은 벌점이 작고 벽에 붙는 궤적만 크게 벌점을 받는다.
- 결과적으로 **"가운데로 가라"는 Global의 역할, "부딪히지 마라"는 Local의 역할**로 나눴다.

### 7.4 MPPI 튜닝 — critic 조합의 효과

| critic | 가중치 | 역할 |
|---|---|---|
| `PathAlignCritic` | 14.0 | 궤적이 전역 경로 위에 있도록 (경로와의 거리) |
| `PathFollowCritic` | 5.0 | 경로를 따라 앞으로 진행하도록 (경로상의 먼 점을 향해) |
| `PathAngleCritic` | 2.0 | 경로 방향을 바라보도록 |
| `CostCritic` | 3.81 | Local Costmap 비용 (충돌 회피) |
| `GoalCritic` / `GoalAngleCritic` | 5.0 / 3.0 | 목표 1.4m / 0.5m 안에서 위치·방향 맞추기 |
| `PreferForwardCritic` | 5.0 | 후진 억제 |
| `ConstraintCritic` | 4.0 | 속도 한계 준수 |

조합별 효과:
1. **PathAlign(14) ≫ CostCritic(3.81) + 가운데로 난 전역 경로** → 좁은 틈 통과의 핵심. 전역 경로가 이미 틈 중앙이므로 PathAlign이 "중앙으로 가라"를 MPPI에 전달한다. CostCritic이 더 크면 틈 앞에서 망설이며 진입을 포기하고, 0이면 슬라럼 원기둥에 스친다. 가파른 Local Inflation 덕에 CostCritic은 실제로 가까운 궤적만 걸러낸다.
2. **PathFollow + PathAngle** → 동쪽 슬라럼처럼 경로가 좌우로 휘는 곳에서 미리 방향을 틀게 한다. PathAlign만 있으면 경로 위에 머물려고만 해서 진행이 느려진다.
3. **Goal/GoalAngle과 Path critic의 전환** → Path critic은 `threshold_to_consider` 0.5m 안에서 꺼지고 Goal critic이 1.4m 안에서 켜진다. 목표 근처에서 "경로 따라가기"와 "목표 자세 맞추기"가 서로 싸우지 않게 역할이 넘어간다.
4. **PreferForward + `vx_min = −0.10`** → 평소엔 전진만 하지만, 틈 앞에서 각도가 틀어졌을 때 조금 후진해 다시 정렬할 수 있다.
5. **속도 한계** (`vx_max` 0.22, `wz_max` 1.5, 가속 1.5): velocity_smoother와 같은 값으로 맞춰 MPPI가 계획한 속도가 스무더에서 잘리지 않게 했다. 실제 로봇 펌웨어의 한계(0.30 m/s, 2.0 rad/s)보다 작아 모터가 포화되지 않는다.

### 7.5 결과 (t3, 같은 파라미터로 4개 방 연속 순회: 5/5 성공, 총 293초)

| 목표 | 결과 | 시간 | 복구 | 도착 오차(실제 위치) |
|---|---|---|---|---|
| 북 (6.9, 0) | 성공 | 63 s | 4 | 0.06 m |
| 동 (0, −6.9) | 성공 | 64 s | 0 | 0.09 m |
| 남 (−6.9, 0) | 성공 | 64 s | 0 | 0.09 m |
| 서 (0, 6.9) | 성공 | 62 s | 0 | 0.12 m |
| 원점 (0, 0) | 성공 | 36 s | 0 | 0.11 m |

- 시연 영상: [`3_narrow_world_nav.mp4`](docs/videos/3_narrow_world_nav.mp4) — 왼쪽: 전체 지도 + Global Costmap + 경로, 오른쪽: 로봇을 따라가는 Local Costmap + MPPI 샘플 궤적, 오른쪽 위: 목표/남은 거리/복구 횟수.
- 영상 녹화 회차(같은 파라미터)도 5/5 성공, 복구 0회, 총 267초(북 32 s / 동 67 s / 남 64 s / 서 63 s / 원점 38 s), 도착 오차 0.05~0.13 m.
- t3의 북쪽 방에서만 복구가 4번 있었다(복구 후 재계획해 통과). 그 회차는 BT 로그를 남기지 않아 어떤 실패였는지는 확인하지 못했다. 상자 사이 틈은 Global Costmap에서 통과 가능한 칸이 3줄(15cm)뿐이어서, 장애물 칸이 잡음으로 한 칸만 넓게 찍혀도 경로가 끊길 수 있는 구간이다. 녹화 회차에서는 복구 없이 지나갔다.

---

## 8. 파트 4 — Behavior Tree (프로젝트 #2)

![BT](docs/images/4_bt_nav_to.png)

- 원본 BT의 복구(Costmap 초기화 → 90° Spin → Wait → BackUp)는 위치 추정이 크게 틀린 경우를 못 고친다. 그래서 복구 파트를 **약한 복구 → 강한 복구**로 올라가는 `RoundRobin`으로 다시 짰다.
  1. `LocalRelocalization`: 360° 회전 → 회전 **후** Costmap 초기화 (틀린 자세로 찍힌 가짜 벽 제거)
  2. `WaitAndReplan`: 3초 대기 → Global Costmap 초기화 (지나가는 장애물 대응)
  3. `GlobalRelocalization`: 직전 Spin이 성공했을 때만(`IsFreeToRotate`) 파티클을 맵 전체에 퍼뜨리고 2바퀴 회전
- 초기 방향을 180° 틀리게 준 시나리오에서 원본 0/6 → 수정본 5/8 성공.
- 이 BT(`behavior_trees/nav_to.xml`)를 최종 프로젝트의 시뮬레이션과 실제 로봇 주행에 그대로 쓰도록 설정했다.
- 시연 영상: [`4_bt_recovery.mp4`](docs/videos/4_bt_recovery.mp4) (자세한 설계·실험은 `Project02/README.md`)

---

## 9. 파트 5 — 실제 로봇 하드웨어 자율주행

### 9.1 시뮬레이션 → 실제 로봇: 무엇을 대신 만들어야 하나

| 데이터 | Gazebo에서는 | 실제 로봇에서는 (이번 설계) | 주기 |
|---|---|---|---|
| `/scan` | gpu_lidar 센서 | ESP32 `lidar_task`가 LD06 패킷 → 360칸 LaserScan → `micro_ros_task`가 발행 | LiDAR 한 바퀴마다 (~10 Hz) |
| `/odom` | DiffDrive 플러그인 | ESP32 `control_task`가 엔코더로 계산 → `micro_ros_task`가 발행 | 계산 50 Hz, 발행 20 Hz |
| TF `odom→base_footprint` | ros_gz_bridge | PC `odom_dynamic_tf`가 `/odom`으로 생성 | /odom과 같음 |
| TF `base_footprint→base_scan` | TB3 URDF | PC `robot_state_publisher` + `pcb_robot.urdf` | 정적 |
| `/cmd_vel` 실행 | DiffDrive 플러그인 | ESP32 `control_task`의 바퀴 속도 PI 제어 | 50 Hz |
| `/clock` | Gazebo | 없음 (`use_sim_time:=false`), ESP32가 Agent와 시간 동기화 | — |

- **오도메트리를 ESP32에서 계산하는 이유**: 엔코더 count를 PC로 보내 계산하면 Wi-Fi 지연·손실이 그대로 위치 오차가 된다. ESP32에서 50Hz로 빠짐없이 적분하고, 결과(위치)만 보내면 패킷이 하나 빠져도 다음 패킷에 누적값이 들어 있어 오차가 생기지 않는다.
- **TF를 ESP32가 아니라 PC에서 만드는 이유**: micro-ROS로 `/tf`까지 보내면 메시지가 늘어난다. `/odom`에 이미 같은 정보가 있으므로 PC의 `odom_dynamic_tf`가 받아서 TF로 바꾼다. 이 노드는 ESP32 시각이 PC 시각과 0.5초 넘게 차이 나면 경고하고 PC 시각을 쓴다(시간 동기화 실패 대비).

### 9.2 `main.cpp` — RTOS Task 설계

| Task | 코어 | 우선순위 | 주기 | 하는 일 |
|---|---|---|---|---|
| `control_task` | 1 | **7 (최고)** | 20 ms (`vTaskDelayUntil`) | 엔코더 → 오도메트리 → cmd_vel → 좌/우 PI 속도 제어 → PWM |
| `lidar_task` | 1 | 6 | UART 데이터가 올 때마다 (block) | 패킷 동기화·CRC → 각도 보간 → 360칸 → 한 바퀴 완성 시 공유 버퍼로 |
| `micro_ros_task` | 0 | 5 (CONFIG) | 루프 (spin 5ms + 1 tick) | Agent 연결, /odom 타이머 발행, /scan 발행, /cmd_vel 구독, 시간 동기화, 연결 감시 |

**왜 이렇게 나눴나**
- **제어가 가장 높다**: 속도 = 거리/시간이므로 주기가 흔들리면 속도 측정과 오도메트리가 바로 틀어진다. `vTaskDelayUntil`로 절대 주기를 지키고, 실제 경과 시간 `dt`도 `esp_timer`로 재서 쓴다.
- **LiDAR가 그다음**: 230400 baud로 초당 약 23KB가 들어온다. UART 버퍼(4KB ≈ 170ms)가 넘치기 전에 읽어야 한다. `uart_read_bytes`는 데이터가 없으면 task를 block시켜 CPU를 양보하므로, 우선순위가 높아도 제어 task를 굶기지 않는다.
- **통신이 가장 낮다**: Wi-Fi는 지연이 들쭉날쭉하다. 통신이 멈춰도 제어와 LiDAR는 계속 돈다.
- **코어 분리**: ESP-IDF의 Wi-Fi 내부 task가 코어 0에서 돈다. 시간에 민감한 제어·LiDAR는 코어 1에 고정하고, micro-ROS는 Wi-Fi와 같은 코어 0에 둔다.
- **Task 간 데이터**: `g_odom`(제어→통신), `g_cmd`(통신→제어), `g_scan_ranges`(LiDAR→통신)를 `portMUX` 스핀락으로 보호한다. 임계구역에서는 복사만 하고 계산·발행은 밖에서 해서 잠금 시간을 최소로 했다.

**`control_task` 세부**
1. 4개 엔코더를 ESP32 **PCNT 하드웨어 카운터**로 센다. GPIO 인터럽트 방식은 바퀴 4개 × 4체배 × 최대 속도에서 초당 수만 번 인터럽트가 걸려 CPU를 잡아먹는다. PCNT는 하드웨어가 세고 task는 값만 읽는다. ±30000에서 넘치면 `accum_count`가 자동으로 누적한다.
2. 앞뒤 바퀴 평균으로 좌/우 이동량 → 4.2절 식으로 (x, y, yaw, v, w).
3. `/cmd_vel`이 0.5초 넘게 안 오면 정지 (Wi-Fi 끊김·PC 종료 시 폭주 방지).
4. $v_{L,R} = v \mp \omega L_{eff}/2$ → 한쪽마다 **피드포워드(데드밴드 PWM 45 + 500·|v|) + PI(속도 오차)**. 목표가 0이면 적분을 비우고 바로 0(정지 떨림 방지), 목표와 반대 방향으로는 구동하지 않음(감속은 PWM을 줄여서).

**`lidar_task` 세부**
1. 헤더 0x54 0x2C를 찾을 때까지 1바이트씩 읽고 나머지 45바이트를 읽는다.
2. CRC8(다항식 0x4D)이 틀리면 버린다 → 깨진 패킷이 허공에 점을 찍는 것을 막는다.
3. 시작·끝 각도로 12개 점의 각도를 보간한다. 라이다 각도는 **시계 방향, 0° = 로봇 뒤**(Front 180, Left 90, Right 270)이고 ROS는 **반시계 방향, 0 = 앞**이므로 `ROS = 180 − lidar`로 바꾼다. 그래서 URDF의 `base_scan`은 회전 없이(rpy 0) 둔다.
4. 1° 칸에 점이 여러 개면 가장 가까운 값(안전 쪽), 측정 없는 칸은 `+inf`(REP-117: 반사 없음 → Costmap이 그 방향을 비움).
5. 각도가 360→0으로 넘어가면 한 바퀴 완성 → 공유 버퍼로 복사. stamp는 **한 바퀴의 가운데 시각**으로 둔다(회전하는 동안의 평균 자세).

**`micro_ros_task` 세부**
1. Agent가 켜질 때까지 ping으로 기다린 뒤 노드 `pcb_robot_mcu`, `/scan`·`/odom` publisher, `/cmd_vel`(Twist) subscriber, 50ms odom 타이머를 만든다. `ROS_DOMAIN_ID` 15.
2. **Reliable QoS**: LaserScan(약 1.5KB), Odometry(약 0.7KB)는 UDP 패킷 하나(MTU 512B)보다 크다. Best Effort는 조각 전송이 안 되므로 Reliable로 보낸다(스트림 버퍼 512B × 4 = 2KB 안). 발행이 Wi-Fi 상태 때문에 오래 막히지 않도록 publisher별 대기 시간을 100/50ms로 제한했다.
3. **시간 동기화**: Agent와 시계를 맞춰(`rmw_uros_sync_session`) `ROS 시각 = esp_timer + offset`으로 stamp를 찍고, 30초마다 다시 맞춘다.
4. **연결 감시**: 1초마다 ping, 5번 연속 실패하거나 발행이 40번 연속 실패하면 모터를 멈추고 재부팅해 다시 접속한다.

**빌드 확인**: ESP-IDF v5.5.5 + `micro_ros_espidf_component` 24.0.0으로 `idf.py build`를 통과했다(경고 없음; 앱 0xdddf0 B, 1MB 파티션의 13% 남음). 처음 빌드에서 두 가지를 고쳤다.
- `rmw_uros_set_publisher_session_timeout()`은 rmw 계층 핸들을 받는다. 그래서 `rcl_publisher_get_rmw_handle(&publisher)`로 꺼내서 넘긴다(rcl publisher를 그대로 넘기면 컴파일 에러).
- `rclc_timer_init_default()`는 Jazzy에서 deprecated다. `rclc_timer_init_default2(..., autostart=true)`로 바꿨다.

### 9.3 실제 로봇 결과
펌웨어(`main.cpp`)는 9.1~9.2절 설계대로 완성해서 빌드까지 확인했다. 하지만 수업 시간이 부족해서 이 펌웨어를 실제 로봇에 올려 맵핑과 자율주행을 하는 파트 5는 하지 못했다.

| 단계 | 결과 | 내용 |
|---|---|---|
| teleop 실물 주행 | 성공 | USB(UART) 연결로 `teleop_twist_keyboard` 4바퀴 구동, LiDAR 회전 확인 |
| 맵핑(`final_map`)·자율주행 | 못 함 | 시간 부족 |

- 영상: [`5_real_robot_drive.mp4`](docs/videos/5_real_robot_drive.mp4) (teleop 주행, 2배속)
- 남은 과제: 이 펌웨어를 플래시하고 9.4절 순서로 보정 → `slam:=True`로 맵핑(`final_map`) → 그 지도에서 Nav2 자율주행

### 9.4 하드웨어 보정 절차
실제 로봇마다 다를 수 있는 값은 `main.cpp` 위쪽 설정값에 모아 두었다.

| 순서 | 확인 방법 | 고칠 값 |
|---|---|---|
| 1 | 로봇을 손으로 앞으로 밀면서 `ros2 topic echo /odom` → x가 증가해야 함. 바퀴 하나씩 밀어 보며 부호 확인 | `ENCODER_SIGN` |
| 2 | `teleop_twist_keyboard`로 전진 → 4바퀴가 모두 앞으로 | `MOTOR_SIGN` |
| 3 | 1m 직진 명령 후 줄자로 측정 → /odom x와 비교 | `WHEEL_RADIUS` (또는 `PULSE_PER_REV`) |
| 4 | 제자리 360° 회전 → 실제 각도와 /odom yaw 비교 (실제로 360° 돌았을 때 /odom yaw 누적이 θ°면 `TRACK_SCALE` ← `TRACK_SCALE` × θ/360. 각속도 = (v_R − v_L)/(L × TRACK_SCALE)이므로, odom이 실제보다 많이 돌았다고 하면 키운다. 4륜 스키드 스티어는 바퀴가 미끄러져 보통 1보다 커진다) | `TRACK_SCALE` |
| 5 | RViz에서 LaserScan을 켜고 로봇 정면에 상자 → 스캔이 로봇 앞에 찍히는지 | `LIDAR_FRONT_DEG` |
| 6 | 느린 속도(0.05m/s)에서 안 움직이면 PWM_MIN을 올림 | `PWM_MIN`, `PWM_PER_MPS` |

### 9.5 Wi-Fi 정보 주의
`sdkconfig`에는 menuconfig에서 입력한 Wi-Fi SSID·비밀번호가 평문으로 들어간다. 그래서 제출한 `sdkconfig`는 SSID만 남기고 비밀번호(`CONFIG_ESP_WIFI_PASSWORD`)는 비워 두었다. Agent IP는 기본값(192.168.1.100)이라 플래시 전에 PC IP로 바꿔야 한다.

---

## 10. 소스 코드 및 파일 세부 설명

```text
FinalProject/
├── docs/images, docs/videos       # 그림·영상 (파일명 앞 숫자 = 파트 번호)
├── docs/final_presentation.pptx   # 발표 자료 14장 (시연 영상 5개 포함)
├── docs/final_presentation.pdf    # 같은 내용 PDF
├── robot_navigation/
│   ├── colcon_ws/
│   │   ├── src/final_project/      # ROS 2 패키지
│   │   ├── behavior_trees/nav_to.xml
│   │   ├── map/                    # custom_map, narrow_map (final_map은 실물 맵핑 후 생성)
│   │   ├── rviz/final_config.rviz
│   │   └── sim/                    # 시뮬레이션 재현용 (설치 안 함)
│   ├── firmware/esp32/             # ESP-IDF + micro-ROS 펌웨어
│   └── scripts/                    # arduino-ide, groot2, idfsh
└── README.md
```

### 10.1 `final_project` 패키지
| 파일 | 설명 |
|---|---|
| `launch/full_navigation.launch.py` | **단일 실행 명령.** Agent(있을 때) + `pcb_robot_state_publisher` + `odom_dynamic_tf` + `nav_bringup_final` + RViz2. 인자: `slam`, `map`, `bt_xml`, `params_file`, `rviz_config`, `use_rviz`, `use_agent`, `agent_port`, `use_sim_time` |
| `launch/nav_bringup_final.launch.py` | Project02의 `nav_bringup_bt.launch.py`(nav2_bringup `bringup_launch.py` 기반)에서 패키지 이름, 지도 기본 경로, `bt_xml` 인자를 바꿈. `RewrittenYaml`로 `default_nav_to_pose_bt_xml`을 실행 시 덮어써서 YAML에 절대경로를 적지 않아도 된다. `slam:=True`이면 Nav2 기본 BT로 바꿔 넣는다(2.3절) |
| `launch/pcb_robot_state_publisher.launch.py` | `urdf/pcb_robot.urdf`를 읽어 `robot_state_publisher` 실행 (바퀴는 fixed joint라 joint_states 불필요) |
| `final_project/odom_dynamic_tf.py` | `/odom`(sensor QoS) → TF `odom→base_footprint`. stamp가 0.5초 넘게 어긋나면 경고 후 현재 시각 사용. 5초마다 /odom 수신 주기를 로그로 출력(끊김 확인용) |
| `config/nav2_params.yaml` | 7.3·7.4절 튜닝 + AMCL `set_initial_pose`, `max_particles` 5000 + slam_toolbox 파라미터(`slam:=True` 때 사용) |
| `urdf/pcb_robot.urdf` | 강사님 제공 PCB 로봇 모델 |
| `worlds/` | custom_world, narrow_world (보관용, `setup.py`에 넣지 않음) |

### 10.2 `firmware/esp32`
| 파일 | 설명 |
|---|---|
| `main/main.cpp` | 9.2절 |
| `main/CMakeLists.txt` | `REQUIRES esp_driver_uart esp_driver_ledc esp_driver_pcnt esp_timer` (`MINIMAL_BUILD`라 쓰는 드라이버를 명시) |
| `main/Kconfig.projbuild` | micro-ROS task 스택·우선순위 메뉴 (수업가이드) |
| `main/idf_component.yml`, `dependencies.lock` | micro-ROS component 24.0.0 |
| `main/esp32_serial_transport.*` | 수업가이드 제공 (UART transport, Wi-Fi 사용 시 미사용) |
| `sdkconfig.defaults` | `set-target` 때 들어가는 기본값: XRCE-DDS, WLAN interface, Agent Port 8888, `CONFIG_FREERTOS_HZ=1000` (Wi-Fi·IP는 넣지 않음) |
| `sdkconfig` | `set-target` + menuconfig로 생성. SSID `Hancom_AI_Lab`, 비밀번호는 비움 (9.5절) |

---

## 11. 결과 요약과 시연 영상

| 영상 | 내용 |
|---|---|
| [`1_project1_drive.mp4`](docs/videos/1_project1_drive.mp4) | 프로젝트 #1 실제 로봇 장애물 회피 |
| [`2_oa_mapping_custom_world.mp4`](docs/videos/2_oa_mapping_custom_world.mp4) | simple_yaw_escape_oa로 custom_world 맵핑 |
| [`3_narrow_world_nav.mp4`](docs/videos/3_narrow_world_nav.mp4) | narrow_world 북→동→남→서→원점 자율주행 (빨리감기) |
| [`4_bt_recovery.mp4`](docs/videos/4_bt_recovery.mp4) | 초기 방향 180° 오류에서 BT 복구 |
| [`5_real_robot_drive.mp4`](docs/videos/5_real_robot_drive.mp4) | 실제 PCB 로봇 teleop 주행 (맵핑·자율주행은 시간 부족으로 못 함, 9.3절) |

---

## 12. 기타 참고 사항
- 시뮬레이션 검증은 Ubuntu 24.04 + ROS 2 Jazzy + Gazebo Harmonic에서 했다. 시뮬레이션 로봇은 TurtleBot3 burger 몸체에 LiDAR만 PCB 로봇 위치(x = 0.064m)로 옮긴 모델(`sim/model_pcb`)이다. 몸체 폭(0.178m)이 PCB 로봇(0.171m)과 거의 같다.
- `nav2_params.yaml`의 `default_nav_to_pose_bt_xml`에는 `/home/edu46/...` 절대경로가 적혀 있지만, `full_navigation`/`nav_bringup_final`이 `bt_xml` 인자로 덮어쓰므로 다른 사용자 이름에서도 동작한다.
