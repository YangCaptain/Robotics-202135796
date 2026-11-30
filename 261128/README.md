# 2026.11.28 — Physical AI와 자율주행 파이프라인, LiDAR, Gazebo 장애물 회피 주행

## 1. 개요
Physical AI와 AMR(자율 이동 로봇)의 자율주행 구조(인지–계획–제어)를 배우고,
로봇의 대표 센서와 LiDAR 데이터 구조(`LaserScan`)를 정리했다.
Gazebo 시뮬레이터의 TurtleBot3와 RViz2를 이용해 LiDAR를 시각화하고,
LiDAR 기반 장애물 회피 노드 3종(`simple_oa`, `simple_yaw_oa`, `simple_yaw_escape_oa`)을 구현했다.

## 2. 이론적 배경

### 2.1 왜 High-Level(ROS2)이 필요한가
- MCU로는 장애물 앞에서 회전하는 정도의 단순 반응은 가능하지만, 다음과 같은 **대규모 연산**은 불가능하다.
  - 험지 보행 시 발 디딜 위치·관절 각도·무게중심 계산
  - 카메라 영상의 픽셀 의미 해석, 키포인트 추출, 포인트 클라우드와 영상 결합
  - 사람 다리 인식, 객체 탐지 등 인지 알고리즘
  - 장애물이 나타날 때마다 목표 지점까지의 **경로를 다시 계산**하는 것
- 따라서 이러한 연산은 노트북·미니 PC(SBC)의 ROS2에서 처리하고, MCU는 명령을 받아 모터를 제어한다.

### 2.2 Physical AI와 AMR
- **Physical AI**: 몸체를 가지고 물리 세계와 상호작용하는 AI (휴머노이드, 자율주행차, 드론, AGV/AMR 등)
- **AGV (Automated Guided Vehicle)**: 바닥의 유도선을 따라 이동 (공장)
- **AMR (Autonomous Mobile Robot, 자율 이동 로봇)**
  - 주변 환경을 인지하고, 목적지까지의 경로를 스스로 계산하며, **이동 중에도 계획을 계속 갱신**한다.
  - 사람·다른 로봇과 소통하며 협업할 수 있다.
  - 예: 서빙 로봇, 로봇 청소기, 공항·캠퍼스 안내 로봇, 배달 로봇
  - 범용성·안정성이 높아 가장 흔하고 유용한 Physical AI → 이 수업의 최종 목표가 AMR 자율주행이다.

### 2.3 자율주행 파이프라인: 인지 → 계획 → 제어
| 단계 | 영어 | 역할 |
|---|---|---|
| 인지 | Perception | 센서로 주변 환경을 감지·분석, **로봇 자신의 위치와 상태 추정** |
| 계획 | Planning | 목표까지의 경로·행동 계획. 환경 변화에 맞춰 **주기적으로 갱신** |
| 제어 | Action / Control | 계획에 따라 속도 명령을 내리고, 실제 모터 제어는 MCU가 담당 |

- 로봇은 사람과 달리 **자신이 어디에 있는지 전혀 모른다.** 모든 감각이 차단된 사람과 같아서, 위치 추정 자체가 인지의 핵심 과제다.
- 인지는 가장 빠른 주기로, 계획은 그보다 느리지만 주기적으로(인지·인지·인지 → 계획 수정) 수행된다.

### 2.4 로봇의 대표 센서
| 센서 | 측정 | 특징 |
|---|---|---|
| 카메라 | 영상(픽셀) | 정보량이 압도적으로 많지만 연산량이 크다. 이 수업에서는 사용하지 않음 |
| IMU | 각속도·가속도·지자기 | 지자기는 전자기기 간섭에 취약. 시간이 지나면 오차가 누적되는 **드리프트** 발생 |
| GNSS (GPS) | 위성 3개 이상으로 삼각측량한 위치 | 야외에서 정확하지만 **실내에서는 거의 동작하지 않음** |
| 인코더 | 모터 축의 누적 회전량 | 바퀴 둘레 × 회전수로 **이동 거리** 계산 → 위치 추정에 중요 |
| LiDAR | 레이저 ToF 거리 | 거리만 측정해 정보량은 적지만 **정확도가 매우 높음** |

- 서보모터는 현재 각도만 알 수 있고, 일반 DC 모터는 몇 바퀴 돌았는지 알 수 없다. 인코더는 처음부터 **총 몇 바퀴(몇 rad) 돌았는지** 알려준다.

### 2.5 LiDAR (Light Detection And Ranging)
- 회전하며 레이저를 쏘고, 반사되어 돌아오는 시간으로 거리를 계산한다. `거리 = (빛의 속도 × 왕복 시간) / 2`
- **2D LiDAR**: 센서 높이의 한 평면을 스캔 → (x, y) 좌표. 2D 지도, 장애물 회피, 위치 추적에 사용
- **3D LiDAR**: 16·32·128 채널로 위아래까지 스캔 → (x, y, z) **포인트 클라우드**. 연산량이 매우 크다.
  - Voxel = Volume + Pixel, 3D 공간을 격자로 나눈 단위
- **한계**: 불투명한 물체 뒤는 **그림자**처럼 측정되지 않고, 유리 같은 투명 물체·거울·비에 취약하다.
- **LiDAR 데이터 ≠ 지도(Mapping)**: LiDAR 점은 현재 위치 기준 상대 좌표를 찍은 **원시 데이터**일 뿐이며, 이를 가공해야 지도가 된다.
- **엔지니어링 관점**: 로보틱스는 "최고"가 아니라 "최선(가장 효율적인 해결)"을 목표로 한다.
  - 270° 제품, 5m/10m/20m 제품처럼 필요한 범위만 측정해 **연산량·가격을 줄인다.**
  - 측정 범위를 넘는 값은 `inf` 로 처리해 계산에서 제외한다.

### 2.6 LaserScan 메시지 구조 (`sensor_msgs/LaserScan`)
| 필드 | 의미 | 시뮬레이션 값 |
|---|---|---|
| `header` | 시각, 기준 좌표계(`frame_id`) | |
| `angle_min` / `angle_max` | 최소·최대 각도 (rad) | 0 / 6.28 (= 2π, 360°) |
| `angle_increment` | 측정점 사이 각도 | 0.017 rad (= 1°) |
| `time_increment` / `scan_time` | 점 사이 시간 / 한 바퀴 시간 | 시뮬레이션에서는 미설정 |
| `range_min` / `range_max` | 측정 가능 거리 (m) | 0.12 / 3.5 |
| `ranges` | **측정 거리 리스트** (m) | 360개 |
| `intensities` | 반사 강도 (투명도 판단) | 시뮬레이션·실습 LiDAR는 지원 안 함 |

- 각도·거리 범위·점 개수는 **하드웨어 스펙**이고, `ranges` 만 실제 측정값이다.
- 시뮬레이션에도 **센서 노이즈**가 반영되어 있어, 같은 벽도 1.02m, 0.99m처럼 매번 다르게 측정된다. (RViz에서 점이 깜빡이는 이유)

### 2.7 Gazebo와 RViz2
- **Gazebo**: 물리 시뮬레이터. 로봇이 넘어지지 않았는지 확인하는 용도
- **RViz2 (ROS Visualization)**: 로봇이 **인지·계획·행동**하는 모든 것을 시각화. 실제 작업은 RViz를 보며 진행한다.
  - RobotModel: Description Topic을 `/robot_description` 으로 선택
  - Fixed Frame: `map` 이 아직 없으므로 `base_footprint` 로 설정
  - LaserScan: Topic을 `/scan` 으로 선택, 점 크기 0.03 정도
- **디버깅 명령어**: `ros2 topic list`, `ros2 topic echo`, `ros2 topic info -v`
  (Publisher/Subscription count가 설계와 일치하는지 확인)
- 시뮬레이션이 이상할 때(로봇 사라짐·분신·혼자 이동)는 관련 프로세스를 모두 종료(`pkill`)하고 다시 실행한다.

### 2.8 QoS: LiDAR는 Best Effort
| Reliability | 의미 | 적합한 데이터 |
|---|---|---|
| Reliable | 유실 시 재전송, 모든 데이터 전달 보장 | 명령, 설정 값 |
| Best Effort | 유실돼도 재전송하지 않음 | **센서 데이터** |

- LiDAR는 0.3초 전 데이터보다 **지금 데이터가 중요**하므로 실시간성을 위해 Best Effort를 사용한다.

### 2.9 속도 명령: TwistStamped
- `geometry_msgs/TwistStamped` = `header` + `twist` (`linear` x, y, z / `angular` x, y, z)
- 차동 구동 로봇은 **`linear.x`(전진·후진)** 와 **`angular.z`(제자리 회전)** 만 제어할 수 있다.
  - y축 이동(옆으로), z축 이동(위로), x·y축 회전은 불가능
- `angular.z` 양수 = 반시계 방향(좌회전), 음수 = 시계 방향(우회전)
- Gazebo는 정확히 `/cmd_vel` 토픽 이름과 `TwistStamped` 타입을 기대한다.
- 명령 노드를 종료해도 마지막 속도가 유지되므로, 정지하려면 teleop 등으로 0을 발행해야 한다.

### 2.10 반응형 장애물 회피 알고리즘 설계
단순한 것부터 시작해 문제점을 하나씩 해결하며 발전시킨다.
1. **정면 한 점만 확인** → 가까우면 180° 회전 → 같은 곳을 왔다 갔다 하는 문제
2. **항상 왼쪽으로 회전**, 정면이 임계값보다 멀어질 때까지 → 코너를 지난 직후 몸체가 부딪히는 문제 (한 점만 보기 때문)
3. **정면 ±30°(총 60°) 구간 확인** → 몸체 폭까지 고려 가능
   - 정지 판단: 구간 전체의 **최솟값**이 임계값보다 작으면 정지
   - 회전 방향: 왼쪽 30개 **평균**과 오른쪽 30개 평균을 비교해 **더 넓은 쪽**으로 회전 (가중 평균도 가능)
4. **문제: Local Minimum(국소 최소점)** → 코너·움푹 들어간 곳에서 좌·우 회전을 반복하며 갇힌다.

### 2.11 상태 머신(State Machine)과 Odometry
- **상태 머신**: 로봇의 행동을 상태(MOVE, TURN 등)로 나누고, 상태마다 할 일과 전환 조건을 정한다.
  - TURN 상태에서는 매 순간 직진/회전을 다시 판단하지 않고 **정해진 각도(30°)만큼 회전에만 집중** → 떨림 방지
- **Odometry (`/odom`, `nav_msgs/Odometry`)**: 로봇의 **누적 이동량**. 시작점 기준으로 이동량을 누적해 현재 위치·방향을 추정한다.
  - `pose.pose.position` (x, y, z), `pose.pose.orientation` (쿼터니언), `twist` (현재 속도), `covariance` (불확실성)
- **Pose(자세)** = 위치(Position) + 방향(Orientation)
- 목표 각도 도달 판정에는 **허용 오차(tolerance)** 를 사용한다. 실수 두 개가 정확히 같아지는 일은 없기 때문이다.

### 2.12 방향 표현: 오일러 각과 쿼터니언
- **오일러 각 (Roll, Pitch, Yaw)**
  - Roll: x축 회전(옆으로 구르기), Pitch: y축 회전(앞뒤 끄덕임), Yaw: z축 회전(제자리 회전)
  - 축들이 **부모–자식(계층) 관계**로 정해진 순서대로 회전한다.
    → 회전 순서가 없으면 같은 각도 조합이 여러 자세를 의미하게 되므로, 순서를 고정해 **각도 3개 = 자세 1개**가 되게 한다.
  - **짐벌락(Gimbal Lock)**: 가운데 축(Pitch)이 ±90°가 되면 첫 번째 축과 세 번째 축이 겹쳐 **자유도 하나를 잃는다.**
- **쿼터니언 (x, y, z, w)**: `w + xi + yj + zk` 형태의 사원수(실수 + 허수 3개)
  - 축 순서 없이 회전축과 회전각으로 한 번에 표현해 **짐벌락이 없다.**
  - 단위 쿼터니언(제곱합 = 1)이라 값은 4개지만 자유도는 3이다.
  - 사람이 직관적으로 이해하기 어렵기 때문에, 계산은 쿼터니언으로 하고 필요할 때 오일러(Yaw)로 변환한다.
  - ROS 순서는 **(x, y, z, w)**, `(0, 0, 0, 1)` = 회전 없음

### 2.13 Recovery Action (탈출 동작)
- 로보틱스 시스템에는 거의 항상 **리커버리(회복) 동작**이 있다. 문제가 생겼을 때 이를 감지하고 해결 상태로 전환하는 것이다.
- **로봇 청소기 방식**: 갇히면 **후진**한 뒤 다른 방향으로 회전해 다른 길로 간다.
- **벽 따라가기(Wall Following)**: 한쪽 벽을 따라가면 결국 출구를 찾지만, 비효율적이고 기둥·장난감 같은 독립 장애물 주위를 영원히 돌 수 있다.
- 핵심은 **"갇혔다는 것을 어떻게 판단하는가"** 와 그때의 **상태 전환**이다.

### 2.14 TF (좌표 변환) 개요
- 로봇의 센서·바퀴·몸통 위치와 그 사이 관계를 관리하는 좌표 변환 시스템. TF 없이는 로보틱스가 불가능하다.
- **프레임(Frame)**: 좌표를 정의하는 기준. 절대 좌표는 없고 항상 더 상위 프레임이 있다(부모–자식 관계).
- TurtleBot3 TF 트리: `map` → `odom` → `base_footprint` → `base_link` → 센서·바퀴
  - `map`: 지도 기준 (사실상 절대 좌표)
  - `odom`: **로봇의 출발 지점이 원점**인 프레임
  - `base_footprint`: 로봇 중심을 바닥에 투영한 점
  - `base_link`: 로봇의 실제 중심
- **Static TF**(움직이지 않는 관계, 한 번만 발행) / **Dynamic TF**(계속 변하는 관계, 주기적으로 발행)
- **Broadcaster**(TF 방송) / **Listener**(TF 수신)
- `TransformStamped` = `header.frame_id`(부모) + `child_frame_id`(자식) + `transform`(`translation` + `rotation` 쿼터니언)

## 3. 핵심 기술

### 3.1 simple_oa — 즉시 반응형
- `/scan` 을 구독하고, 스캔이 들어올 때마다 콜백에서 바로 `/cmd_vel` 을 발행 (타이머 없음)
- `ranges[:31]`(앞쪽 왼편 0~30°)과 `ranges[-30:]`(앞쪽 오른편 330~359°)에서 `inf/nan` 을 제외
- 정면 최솟값 > 0.25m → 직진 (`linear.x = 0.2`, `angular.z = 0`)
- 아니면 정지 후 회전 (`linear.x = 0`, 왼쪽 평균이 크면 `angular.z = +0.5`, 아니면 `-0.5`)

### 3.2 simple_yaw_oa — 상태 머신 + 정해진 각도 회전
- `/odom` 을 구독해 쿼터니언을 `euler_from_quaternion()` 으로 변환, **Yaw만 사용**
- **MOVE**: 앞이 막히면 회전 방향을 정하고 `target_yaw = current_yaw ± 30°` 로 설정 후 TURN으로 전환
- **TURN**: `angle_diff = normalize(target − current)` 가 허용 오차(0.05 rad)보다 크면 남은 각도 방향으로 회전, 이내면 MOVE로 복귀
- `normalize_angle(a) = atan2(sin a, cos a)` 로 각도를 −π~π로 맞춰, ±π 경계를 넘을 때 반대 방향으로 도는 문제를 막는다.

### 3.3 simple_yaw_escape_oa — 탈출(후진) 상태 추가
- 상태: **MOVE / TURN / BACKUP**
- **갇힘 판단**
  - 정면이 0.15m보다 가까움 (회전하면 몸체가 걸릴 위험)
  - 앞이 열리지 않은 채 30° 회전을 **6번 연속**(180°) 반복
- **BACKUP**: 1초 동안 `linear.x = −0.1` 로 후진한 뒤, 넓은 쪽으로 다시 회전
- **안전장치**: 뒤쪽(180° ±30°) 최솟값이 0.20m보다 가까우면 후진하지 않고 회전만 한다.
- 측정값이 없는 쪽(`inf` 만 있음)은 평균을 `inf`(열린 공간)로 처리해, 장애물 쪽으로 회전하는 오류를 막는다.

```
         앞이 열림 (turn_count 초기화)
   ┌────────────────────────────────────┐
   ▼                                    │
 [MOVE] ── 앞 < 0.25m ──▶ [TURN] ── 목표 각도 도달 ──┘
   │                        ▲
   │ 앞 < 0.15m 또는         │ 1초 후
   │ 6회 연속 회전           │
   └───────▶ [BACKUP] ──────┘   (뒤가 막혀 있으면 BACKUP 생략)
```

## 4. 실험 과정
1. `~/.bashrc` 에 `export TURTLEBOT3_MODEL=burger` 추가
2. `ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage1.launch.py` 로 Gazebo 실행
3. `ros2 topic pub` 으로 `/cmd_vel` 에 `TwistStamped` 를 발행해 로봇 이동, `ros2 topic echo / info -v` 로 확인
4. RViz2에 RobotModel, LaserScan 추가, `/scan` 구조 확인, QoS를 Best Effort로 변경
5. `dqn_stage2` 월드에서 시각화를 직접 반복, teleop으로 주행
6. `3_lidar` 패키지 생성 → `simple_oa`, `simple_yaw_oa` 템플릿 완성 → `setup.py` 등록 → 빌드 후 주행
7. 코너에서 갇히는 문제를 확인하고 `simple_yaw_escape_oa` 작성

## 5. 결과 및 분석

### 결과
- `simple_oa`: 장애물 앞에서 멈추고 넓은 쪽으로 회전하며 맵을 주행했다.
- `simple_yaw_oa`: 30°씩 정확히 회전한 뒤 직진해, `simple_oa` 보다 회전·직진 전환이 안정적이었다.
- `simple_yaw_escape_oa`: 코너에서 연속 회전 후 후진해 빠져나오는 것을 확인했다.

### 잘 안 된 점과 원인
- **Local Minimum**: `simple_oa` 는 코너에서 좌·우 평균이 비슷해 스캔마다 회전 방향이 바뀌며 떨렸다. 매 스캔마다 방향을 다시 판단하고 상태(기억)가 없기 때문이다.
- **벽에 붙어 다니는 경향**: 정면 60°만 보고 판단하므로 측면 장애물에 가까이 붙어 주행했다.
- **측정 불가 값 처리**: 템플릿처럼 측정값이 없는 쪽의 평균을 0.0으로 두면 "가장 가까움"으로 계산되어, 트인 공간이 아닌 **장애물 쪽으로 회전**할 수 있다. (`simple_yaw_escape_oa` 에서 `inf` 로 수정)
- **시뮬레이션 버그**: 로봇이 분신처럼 두 개로 보이거나 혼자 움직이는 경우가 있어 프로세스를 모두 종료 후 재실행했다.
- **멈추지 않는 로봇**: 노드를 종료해도 마지막 속도 명령이 유지되어, teleop으로 0을 보내 정지시켰다.

### 보완할 점
- 회전 각도·임계값·연속 회전 횟수를 맵 특성에 맞게 튜닝
- 후진 후에도 같은 방향으로 다시 갇히지 않도록 직전 회전 방향을 기억해 반대로 시도
- 지도(SLAM)와 전역 경로 계획을 사용하면 Local Minimum을 근본적으로 피할 수 있다.

## 6. 파일 구조
```
261128/
├── README.md
├── setup.py
├── simple_oa.py              # 즉시 반응형 장애물 회피
├── simple_yaw_oa.py          # Odometry Yaw 기반 상태 머신 회피 (30° 회전)
└── simple_yaw_escape_oa.py   # 상태 머신 + 후진 탈출(Recovery) 회피
```

## 7. 실행 방법

### 의존성
- Ubuntu 24.04, **ROS2 Jazzy**
- `turtlebot3_gazebo`, `turtlebot3_teleop` (TurtleBot3 시뮬레이션 패키지)
- `tf_transformations` (`sudo apt install ros-jazzy-tf-transformations`)
- 환경 변수: `export TURTLEBOT3_MODEL=burger`

### 패키지 준비
```bash
cd ~/robot_navigation/colcon_ws/src
ros2 pkg create --build-type ament_python 3_lidar --dependencies rclpy sensor_msgs geometry_msgs nav_msgs
cp simple_oa.py simple_yaw_oa.py simple_yaw_escape_oa.py 3_lidar/3_lidar/
```
`setup.py` 의 `console_scripts`:
```python
'simple_oa = 3_lidar.simple_oa:main',
'simple_yaw_oa = 3_lidar.simple_yaw_oa:main',
'simple_yaw_escape_oa = 3_lidar.simple_yaw_escape_oa:main',
```

### 실행
```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 3_lidar
source install/setup.bash

ros2 launch turtlebot3_gazebo turtlebot3_dqn_stage2.launch.py   # 터미널 1
ros2 run 3_lidar simple_yaw_escape_oa                            # 터미널 2 (또는 simple_oa / simple_yaw_oa)
```
정지: 노드 종료 후 `ros2 run turtlebot3_teleop teleop_keyboard` 실행 (0 속도 발행)
