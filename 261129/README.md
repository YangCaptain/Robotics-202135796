# 2026.11.29 — TF 실습, LaserScan 좌표 변환, LiDAR Mapper, SLAM과 Localization

## 1. 개요
가상의 프레임(`hello_odom`, `hello_base_link`, `hello_laser`, `hello_imu`)을 Static/Dynamic TF로 방송하고,
Listener로 좌표를 변환하는 실습을 했다. 이를 응용해 강사 PC(`ROS_DOMAIN_ID=99`)가 방송하는 **임의의 LaserScan**을 받아
점들의 좌표를 TF로 변환해 주변 형태를 파악했고, Gazebo에서 LaserScan을 `odom` 좌표로 누적하는 `lidar_mapper` 를 구현했다.
이후 SLAM(slam_toolbox)으로 지도를 작성하고, Localization 이론(Odometry, ICP, Kalman Filter, Particle Filter, AMCL)을 정리했다.

## 2. 이론적 배경
> TF의 기본 개념(프레임, map/odom/base_footprint/base_link)은 261128 참고

### 2.1 TF 방송: Static vs Dynamic
| 구분 | Static TF | Dynamic TF |
|---|---|---|
| 관계 | 고정된 두 프레임 (몸통–센서) | 계속 변하는 두 프레임 (odom–로봇) |
| 클래스 | `StaticTransformBroadcaster` | `TransformBroadcaster` |
| 방송 시점 | `__init__` 에서 **한 번만** | **타이머**로 주기적으로 (예: 0.1초) |
| 수정 | 한 노드에서 최초 방송 후 수정 불가 → 새 노드로 다시 방송 | 매 주기마다 새 값 방송 |

- 방송 함수: `broadcaster.sendTransform(tf)` (토픽의 `publisher.publish()` 에 해당)
- `TransformStamped` 구성
  - `header.stamp`: 현재 시각, `header.frame_id`: **기준(부모) 프레임**
  - `child_frame_id`: 기준 프레임에서 위치를 나타낼 **자식 프레임** (헤더 밖에 있는 필드)
  - `transform.translation` (x, y, z 이동) + `transform.rotation` (쿼터니언, `(0,0,0,1)` = 회전 없음)

실습에서 방송한 관계
| 부모 → 자식 | translation | 종류 |
|---|---|---|
| `hello_base_link` → `hello_laser` | (0.2, 0.3, 1.0) | Static |
| `hello_base_link` → `hello_imu` | (0.0, 0.0, −1.0) | Static |
| `hello_odom` → `hello_base_link` | (cos a, sin a, 0), a += 0.05 rad / 0.1 s | Dynamic → **원을 그리며 이동** |

### 2.2 TF Listener와 Buffer
- `tf2_ros.Buffer()` 는 Listener가 들은 좌표 관계를 적어 두는 **수첩**이다. 방송되는 관계를 모두 기억할 수 없으므로 버퍼에 기록하고, 필요할 때 이를 보고 계산한다.
- `tf2_ros.TransformListener(buffer, node)` 가 방송을 듣고 버퍼에 기록한다.
- `buffer.transform(point, target_frame)`: 점(`PointStamped`)을 **목표 프레임 기준 좌표**로 변환
- `PointStamped` = `header`(frame_id, stamp) + `point`(x, y, z)

**예시**: `hello_base_link` 원점 `(0, 0, 0)` 을 `hello_laser` 기준으로 변환하면 → **(−0.2, −0.3, −1.0)**
레이저는 베이스 기준 (0.2, 0.3, 1.0)에 있으므로, 반대로 레이저 기준에서 베이스는 그만큼 반대 방향에 있다.

### 2.3 RViz의 Fixed Frame
- RViz 화면을 **어느 프레임의 원점 기준으로 볼 것인지** 정하는 설정
- `hello_base_link` 로 고정하면 로봇은 가만히 있고 `hello_odom` 이 로봇 주위를 도는 것처럼 보인다.
- `odom` 이나 `map` 처럼 **실제 세계에 고정된 프레임**을 선택해야 로봇이 움직이는 실제 모습을 볼 수 있다.
  (카메라를 걷는 사람에게 달지 않고 바닥에 고정해야 사람이 움직이는 것이 보이는 것과 같다)
- `odom` 프레임의 원점 = **로봇의 출발 위치**, Odometry = 누적 이동량으로 현재 위치를 아는 것

### 2.4 콜백의 트리거 시점 설계
ROS 코드에서는 **"이 줄이 언제 실행되는가"** 를 항상 생각해야 한다.
| 노드 | 실행 시점 | 이유 |
|---|---|---|
| talker | 타이머 만료 시 | 주기적으로 보내야 함 |
| simple_oa | `/scan` 수신 시 | 센서 값에 즉시 반응해 속도 명령 |
| tf_listener | 타이머 | 따로 트리거할 이벤트가 없음 |
| **tf_listener_laser** | **`/scan` 수신 시** | 레이저가 들어올 때 계산하면 됨 |

- Listener의 타이머 콜백과 Scan 콜백을 **둘 다** 두면 같은 계산이 두 경로로 실행되는 설계 오류가 생긴다. → 콜백 하나로 통합

### 2.5 SLAM (Simultaneous Localization And Mapping)
- **위치 추정(Localization)과 지도 작성(Mapping)을 동시에** 수행하는 기술. 로보틱스의 큰 전환점
- **닭과 달걀 문제**
  - 위치를 알려면 지도가 필요하다: Odometry는 출발점 기준 **상대 위치**일 뿐, 지도 위의 절대 위치를 알려면 지도가 필요하다.
  - 지도를 그리려면 위치가 필요하다: 정확한 내 위치를 원점으로 삼아야 LiDAR로 보이는 것을 지도 위에 이어 그릴 수 있다.
- **Odometry ≠ Localization**
  - 인코더 오차 누적, 바퀴 **슬립**(얼음판), 턱에 걸려 헛돎 등으로 각도가 1°만 틀어져도 최종 위치가 크게 달라진다.
  - Odometry만으로 지도를 그리면 **왜곡(distortion)** 이 생긴다. → 지도와 비교해 위치를 **보정(최적화)** 해야 한다.
- **입력**: LiDAR, 카메라, IMU, 인코더, GNSS 등 → LiDAR SLAM, Visual SLAM(v-SLAM) 등으로 불림
  - Visual SLAM은 2D 영상으로 3D를 복원해 오차가 크고 아직 연구가 활발하다.
- **출력**: 로봇 Pose(위치 + 방향) + 지도 (2D Occupancy Map, 3D Point Cloud/Mesh, Topological Map)
- **LiDAR 점 누적 ≠ 지도**: `lidar_mapper` 는 노이즈가 섞인 원시 점을 쌓아 보여주는 것일 뿐 지도 작성이 아니다.

| 방식 | 의미 |
|---|---|
| Online | 이동하면서 **실시간**으로 SLAM (지도 품질은 낮지만 즉시 사용 가능) |
| Offline | 데이터를 저장했다가 고성능 컴퓨터에서 나중에 처리 (고품질 지도) |
| Async | 데이터가 들어오는 대로 즉시 처리 |
| Sync | 특정 시점(최적화 단계, 버퍼가 찼을 때)에 맞춰 처리 |

- 실습: `ros2 launch slam_toolbox online_async_launch.py` (**Online + Async**)

### 2.6 Localization의 전제와 측정 기반 추정
- **Localization**: 지도 위에서 로봇의 Pose(x, y, θ)를 추정하는 문제
- **전제**: ① 로봇 납치 문제(Kidnapped Robot, 순간이동)는 다루지 않는다. ② 시작 위치를 알고 시작한다.
- **측정값만으로 추정(Measurement Estimation)**
  - IMU: 각속도 × 시간 = 회전량
  - **인코더**: 한 바퀴당 펄스 수 **PPR**(Pulses Per Revolution)로 틱을 세어 회전량 계산
    - 예: PPR = 10이면 한 틱 = 36°, 이동 거리 = (틱 수 / PPR) × 2πr
    - 시뮬레이션은 각도를 직접 주므로 **호의 길이 = r × θ**
  - 이렇게 구한 것이 **Wheel(Encoder) Odometry** — Localization의 전 단계

### 2.7 차동 구동(Differential Drive) 기구학
- 조향 장치 없이 좌·우 바퀴 **속도 차이**로 회전 (제자리 회전 가능 → AMR에 적합). 4륜도 좌·우 두 바퀴씩 묶으면 동일
- 좌·우 바퀴 이동 거리 s_L, s_R, 바퀴 사이 거리 L일 때
  - **이동 거리**: Δs = (s_L + s_R) / 2 (직선 거리가 아닌 실제 이동한 호의 길이)
  - **회전 각도**: Δθ = (s_R − s_L) / L
  - 바퀴 속도가 일정하면 경로는 호가 되고, 회전 반지름 R = Δs / Δθ 로부터 x = R·sinΔθ, y = R(1 − cosΔθ)

### 2.8 LiDAR Odometry: Scan-to-Scan Matching (ICP)
- 이전 스캔과 현재 스캔을 맞춰 보며 그 사이 **회전·이동량**을 구한다.
- **ICP (Iterative Closest Point)**
  1. 두 점 집합 P(이전), Q(현재) 준비
  2. 각 점의 **가장 가까운 점**을 대응점으로 정함 (Closest Point)
  3. 각 집합에서 **무게중심**을 빼서 원점으로 정렬 → P′, Q′
  4. P′ᵀQ′ 를 **SVD**(특이값 분해, `UΣVᵀ`)해 회전 행렬 R = VUᵀ 계산, 이후 이동량 t 계산
  5. 오차가 수렴하거나 최대 반복 횟수까지 **반복** (Iterative)
  - 예: P = {(1,0), (0,1), (−1,0)}, Q가 90° 회전한 점들이면 R = [[0,−1],[1,0]] → cosθ = 0, θ = 90°
- **약점**: 긴 복도나 대칭 구조에서는 스캔이 같아 보여 "이동하지 않았다"고 판단한다. 측정 범위 밖으로 잘리는 부분 때문에 오차가 항상 존재한다.
- **Scan-to-Map Matching**: Odometry로 예측한 위치에서 지도상 보일 스캔과 실제 스캔을 비교해 보정 → 진정한 Localization
- 실제로는 **Wheel Odometry + LiDAR Odometry를 융합**한 뒤, LiDAR 등으로 Localization하는 2단계로 이루어진다.

### 2.9 베이지안 추정: Kalman Filter
- 현재 측정값만이 아니라 **과거 상태 + 현재 측정값**으로 현재를 추정한다.
- **Prediction(예측)**: 과거 상태만으로 현재 위치 예측 → **Update(보정)**: 현재 측정값으로 수정
- 핵심: **측정값은 정답이 아니다** (센서 노이즈)
- 장점: 노이즈에 강하고 정확함
- 한계: **선형** 시스템과 **정규분포(가우시안)** 노이즈에서만 정확하다. **하나의 위치만** 추정한다(Deterministic).

### 2.10 확률적 추정: Monte Carlo와 Particle Filter
- **Deterministic**(하나의 위치로 결정) vs **Stochastic**(확률 분포로 여러 가능성을 유지)
  → 대칭 구조에서 "여기일 수도, 저기일 수도"를 남겨 둘 수 있다.
- **Monte Carlo**: 샘플을 매우 많이 뽑아 정답에 근사 (인형 뽑기를 천만 번 하면 실제 확률에 가까워짐), 오차 ∝ 1/√N
- **Particle Filter 4단계**
  1. **Initialization**: 지도에 파티클(가능한 로봇 위치)을 뿌리고 가중치 1/N
  2. **Prediction**: Odometry만큼 모든 파티클을 이동, 슬립 등을 반영해 **노이즈 추가**
  3. **Update**: 각 파티클 위치에서 예상되는 스캔과 실제 LiDAR를 비교(스캔 매칭)해 가중치 재계산 → **정규화**(합 = 1)
  4. **Resampling**: 가중치를 확률로 **중복 허용 랜덤 뽑기**. 좋은 파티클은 늘고 나쁜 파티클은 사라짐 (낮은 확률도 뽑힐 기회는 있음)
- **문제: 다양성 저하** → 파티클이 한곳에 몰려 비슷한 구조의 틀린 위치를 확신하는 **Local Minimum**
- **해결**
  - 샘플 수 증가 (연산량 증가)
  - **Jittering**: 뽑힌 파티클에 노이즈를 더해 퍼뜨림
  - **Systematic Resampling**: 누적 분포(CDF)를 구간으로 나눠 고르게 뽑음
  - **Adaptive Resampling**: **ESS**(Effective Sample Size, 유효 샘플 수)가 낮을 때만 리샘플링, 불확실할 때 **새 파티클을 지도에 추가 생성**
- **최종 위치**: MAP(Maximum A Posteriori) — 가중치가 가장 큰 파티클 선택, `x̂ = argmax wᵢ`

### 2.11 AMCL (Adaptive Monte Carlo Localization)
- Monte Carlo + Adaptive Resampling을 사용하는 위치 추정 기법
- **파티클 수가 고정되지 않음**: 위치가 확실하면 약 2000개 → 500개로 줄이고, 불확실하면(ESS 낮음) 새 파티클 약 1000개를 추가해 가능성을 다시 연다.
- 로봇이 **회전할 때** 파티클이 빠르게 모이며 스캔이 벽에 정렬되고, 특징 없는 빈 공간을 지나면 다시 퍼진다.
- 초기 위치만 정확히 주면(납치 문제 제외) 위치 추정은 대부분 성공한다.

## 3. 핵심 기술

### 3.1 tf_listener_laser — 임의의 LaserScan 좌표 변환
- 점 개수와 각도 간격을 모르는 상태이므로, 값을 가정하지 않고 **메시지 안의 정보**(`angle_min`, `angle_increment`, `ranges`, `header.frame_id`)를 그대로 사용한다.
- `/scan` 콜백에서 바로 계산 (타이머 없음)
  - `angle = angle_min + i × angle_increment`
  - `x = r·cos(angle)`, `y = r·sin(angle)` (레이저 프레임 기준)
  - `frame_id` 는 스캔의 헤더 값을 그대로 사용 → 프레임 이름을 몰라도 동작
  - `tf_buffer.transform(point, 'hello_odom')` 으로 변환해 인덱스와 함께 로그 출력
- `ros2 topic echo /scan --once` 로 확인한 결과: 0 ~ 2π, `angle_increment` = 45° → **점 8개**
- 변환된 좌표를 공책에 그려 보니 **정사각형** 형태였다 (RViz 확인 결과와 일치).

### 3.2 lidar_mapper — 스캔 누적
- `scan_callback` 에서 모든 유효 점을 `odom` 프레임으로 변환해 `self.points` 에 누적
- `publish_markers()` 가 최근 2000개 점을 빨간 구(`MarkerArray`, `/lidar_points`)로 발행
- 스캔은 로봇과 함께 움직이지만, 고정된 `odom` 좌표로 바꿔 쌓으므로 지나온 곳의 벽이 남는다.

## 4. 실험 과정
1. `4_tf` 패키지 생성, `tf_static`, `tf_dynamic`, `tf_listener` 등록 후 빌드
2. Static TF 방송 → Listener로 베이스 원점이 레이저 기준 (−0.2, −0.3, −1.0)임을 확인
3. RViz에 TF 추가, Fixed Frame을 `hello_base_link` / `hello_odom` 으로 바꿔가며 비교
4. `export ROS_DOMAIN_ID=99` 로 강사 PC에 접속해 임의의 `/scan` 수신, `tf_listener_laser` 로 좌표 출력 후 형태 파악
5. `turtlebot3_world` 에서 `simple_yaw_escape_oa` 로 자율 주행하며 `lidar_mapper` 실행, RViz에서 `/lidar_points` 확인
6. `slam_toolbox` online_async로 지도 작성, `ros2 run tf2_tools view_frames` 로 TF 트리 PDF 생성

## 5. 결과 및 분석

### 결과
- Static/Dynamic TF: RViz Fixed Frame이 `hello_odom` 일 때 로봇(`hello_base_link`)이 원을 그리며 도는 모습을 확인했다.
- 임의의 LaserScan: 점 8개(45° 간격)를 변환해 **정사각형** 형태임을 RViz 없이 좌표만으로 파악했다.
- `lidar_mapper`: 주행할수록 `odom` 기준으로 벽의 점이 누적되었다.
- SLAM: 주행하며 지도가 작성되었고, TF 트리에 `map` → `odom` → `base_footprint` → `base_link` → 센서 구조가 생성되었다 (`frames_2026-11-29_16.21.26.pdf`).

### 잘 안 된 점과 원인
- **콜백 이중화**: `tf_listener` 를 복사해 만들면서 타이머 콜백(`lookup_tf`)과 스캔 콜백을 함께 두는 구조가 되었다. 스캔이 들어올 때 계산하면 되므로 스캔 콜백 하나로 통합했다.
- **프레임 이름 하드코딩**: `lidar_mapper` 에서 `frame_id` 를 `'hello_laser'` 로 적으면 Gazebo의 실제 레이저 프레임(`base_scan`)과 맞지 않아 TF 변환에 실패한다. 스캔 헤더의 `frame_id` 를 그대로 쓰도록 수정했다.
- **Fixed Frame 오류**: RViz Fixed Frame이 존재하지 않는 프레임(`base_footprint`)이면 Global Status 에러가 나고 아무것도 보이지 않았다.
- **lidar_mapper 노이즈**: 센서 노이즈 때문에 같은 벽도 점이 퍼져 쌓였다. 단순 누적은 지도가 아니라는 것을 확인했다.

### 보완할 점
- 점 수가 많을 때 `lookup_transform` 을 스캔당 한 번만 하고 모든 점에 같은 변환을 적용하면 효율적이다.
- `lidar_mapper` 에 격자(Occupancy Grid)로 누적하면 노이즈가 줄고 실제 지도에 가까워진다.

## 6. 파일 구조
```
261129/
├── README.md
├── tf_static.py          # hello_base_link → hello_laser, hello_imu Static TF 방송
├── tf_dynamic.py         # hello_odom → hello_base_link Dynamic TF 방송 (원 운동)
├── tf_listener.py        # 베이스 원점을 hello_laser 기준으로 변환
├── tf_listener_laser.py  # 수신한 LaserScan 점들을 hello_odom 기준으로 변환
├── fake_laser.py         # 테스트용 가짜 LaserScan 발행 (hello_laser, 3개 점)
├── lidar_mapper.py       # Gazebo /scan 을 odom 으로 변환해 MarkerArray 누적 발행
└── frames_2026-11-29_16.21.26.pdf   # SLAM 실행 중 TF 트리 (view_frames)
```

## 7. 실행 방법

### 의존성
- Ubuntu 24.04, **ROS2 Jazzy**
- `tf2_ros`, `tf2_geometry_msgs` (`sudo apt install ros-jazzy-tf2-geometry-msgs`)
- `turtlebot3_gazebo`, `slam_toolbox`, `tf2_tools`
- `export TURTLEBOT3_MODEL=burger`

### 패키지 준비
```bash
cd ~/robot_navigation/colcon_ws/src
ros2 pkg create --build-type ament_python 4_tf --dependencies rclpy geometry_msgs sensor_msgs visualization_msgs tf2_ros tf2_geometry_msgs
cp 261129/*.py 4_tf/4_tf/
```
`setup.py` 의 `console_scripts`:
```python
'tf_static = 4_tf.tf_static:main',
'tf_dynamic = 4_tf.tf_dynamic:main',
'tf_listener = 4_tf.tf_listener:main',
'tf_listener_laser = 4_tf.tf_listener_laser:main',
'fake_laser = 4_tf.fake_laser:main',
'lidar_mapper = 4_tf.lidar_mapper:main',
```
```bash
cd ~/robot_navigation/colcon_ws && colcon build --packages-select 4_tf && source install/setup.bash
```

### TF / 임의 LaserScan
```bash
export ROS_DOMAIN_ID=99            # 강사 PC의 /scan 을 받을 때 (터미널마다)
ros2 run 4_tf tf_static            # 터미널 1
ros2 run 4_tf tf_dynamic           # 터미널 2
ros2 run 4_tf tf_listener_laser    # 터미널 3
```
혼자 테스트할 때는 다른 도메인에서 `ros2 run 4_tf fake_laser` 를 함께 실행한다.

### LiDAR Mapper
```bash
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py    # 터미널 1
ros2 run 3_lidar simple_yaw_escape_oa                        # 터미널 2 (자율 주행)
ros2 run 4_tf lidar_mapper                                   # 터미널 3
rviz2                                                        # Fixed Frame: odom, MarkerArray: /lidar_points
```

### SLAM / TF 트리
```bash
ros2 launch slam_toolbox online_async_launch.py              # RViz에 Map 추가 (/map)
ros2 run tf2_tools view_frames                               # 현재 폴더에 frames_*.pdf 생성
```
