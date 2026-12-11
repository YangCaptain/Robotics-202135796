# 2026.12.05 — Occupancy Grid Map, SLAM 사이클, 커스텀 월드, 센서 퓨전(EKF), 설정 파일 커스터마이즈

## 1. 개요

Day 7에서는 SLAM이 지도를 **어떻게 표현하고 계산하는지**(Occupancy Grid, 베이즈 정리)를 배우고, slam_toolbox로 지도를 만들어 저장했다. 이어서 Nav2의 AMCL로 저장한 지도 위에서 위치를 추정해 보고, 대칭 구조에서 Localization이 실패하는 것을 확인했다.

실습은 패키지 4개로 진행했다.

| 패키지 | 내용 |
|---|---|
| `5_slam` | SLAM에 필요한 명령 5개를 launch 파일 하나로 묶음, `random_motion` 노드 |
| `6_gazebo` | 강사님이 제공한 비대칭 커스텀 월드(`custom.world`)를 내 패키지에서 실행 |
| `7_sensor_fusion` | IMU 추가, `robot_localization`의 EKF 노드로 휠 오돔 + IMU 융합 |
| `8_custom_config` | `/opt`의 시스템 파일을 고치는 대신, 설정 파일과 launch 파일을 **내 패키지로 복사해서** 수정 |

ROS 개발은 빈 파일에 코드를 새로 짜는 것보다, **이미 있는 패키지의 launch·설정 파일을 읽고 해석해서 내 환경에 맞게 고치는 일**이 훨씬 많다는 것이 이번 수업의 핵심이었다.

---

## 2. 이론적 배경

### 2.1 SLAM의 순환 의존성

- **위치를 알려면 지도가 필요하다.** 오도메트리(엔코더로 센 바퀴 회전 수)만 믿으면 노이즈와 미끄러짐 때문에 오차가 계속 누적된다. 지금 보이는 것과, 지도에서 그 위치라면 보여야 할 것을 대조해서 위치를 보정해야 한다. 또 좌표 (1, 2)는 **지도 원점(`map` 프레임) 기준**일 때만 의미가 있다.
- **지도를 그리려면 위치가 필요하다.** 내가 지도상 어디에 있는지 알아야, 지금 보이는 벽을 지도의 올바른 위치에 이어 그릴 수 있다. 위치가 틀리면 지도가 휘거나 찌그러진다.

SLAM은 이 둘을 **동시에** 푼다. RViz에서는 지도만 그려지는 것처럼 보이지만, slam_toolbox는 위치 추정도 함께 하고 있다.

| 구분 | 의미 |
|---|---|
| Online / Offline | 실시간 처리 / 데이터를 저장해 두었다가 더 좋은 하드웨어에서 처리 |
| Async / Sync | 들어오는 대로 바로 처리 / 특정 조건(트리거)이 되면 처리 |

실습에서는 `online_async`를 사용했다.

### 2.2 Localization 복습: Particle Filter, ESS, MAP

- **Kalman Filter**는 하나의 위치만 예측하는 **결정론적(deterministic)** 방식이고, **Particle Filter**는 여러 가설(파티클)을 유지하는 **확률적(stochastic)** Monte Carlo 방식이다.
- Particle Filter 4단계:
  1. **초기화**: 파티클을 뿌리고 가중치를 모두 1/N으로 둔다.
  2. **예측**: 로봇이 움직인 만큼 파티클도 움직이되, 슬립·센서 노이즈를 흉내 내는 노이즈를 더한다.
  3. **업데이트**: LiDAR 관측과 비교해 각 파티클이 맞을 확률을 가중치로 만들고, 합이 1이 되게 정규화한다.
  4. **리샘플링**: 가중치에 비례해 다시 뽑는다. 같은 파티클이 여러 번 뽑힐 수 있다.
- 리샘플링을 반복하면 **다양성이 떨어진다.** 이를 막는 기준이 **ESS(Effective Sample Size)**다.

$$ESS = \frac{1}{\sum_i w_i^2}$$

| 가중치 분포 (N=10) | 계산 | ESS |
|---|---|---|
| 하나만 1, 나머지 0 | 1 / 1² | **1** (쓸모 있는 샘플 1개) |
| 모두 0.1로 균일 | 1 / (10 × 0.01) | **10** |

가중치가 고를수록 ESS가 크다. ESS가 낮아졌을 때만 리샘플링하면 다양성을 지킬 수 있다.

- 최종 위치는 **MAP(Maximum A Posteriori)**, 즉 계산이 끝난 사후 확률 중 가장 큰 파티클로 정한다.
- **AMCL(Adaptive Monte Carlo Localization)**: 위치가 불확실할 때는 파티클을 늘리고, 확실할 때는 줄인다. ESS가 낮을 때만 리샘플링한다.

### 2.3 Occupancy Grid Map

지도는 격자(grid)의 각 칸이 **차지되어(occupied) 있는지**를 나타낸 2차원 배열이다. 배열은 곧 이미지이므로, 한 칸은 한 픽셀이고 `resolution`이 "한 픽셀 = 현실의 몇 m"를 정한다.

| 상태 | 의미 |
|---|---|
| Free | 빈 공간 |
| Occupied | 장애물 |
| Unknown | ① **미관측**: 아직 가 보지 않았거나 벽 너머라 보이지 않은 곳 ② **데이터 부족**: 관측은 했지만 확률이 아직 수렴하지 않은 곳 |

예전 `lidar_mapper`는 레이저가 튕긴 점을 그대로 벽이라고 보고 찍기만 했다. 실제 지도에서는 **각 칸이 장애물일 확률**을 계속 갱신한다.

### 2.4 베이즈 정리로 칸의 확률 갱신

$$P(A \mid B) = \frac{P(B \mid A)\,P(A)}{P(B)}$$

**직관 예시 (암 검사):** 유병률 $P(C)=0.02$, 민감도 $P(+\mid C)=0.99$, 위양성률 $P(+\mid \neg C)=0.05$라고 하자.
$C$와 $\neg C$는 서로 겹치지 않고 모든 경우를 덮으므로(MECE), 전확률 공식을 쓸 수 있다.

$$P(+) = P(+\mid C)P(C) + P(+\mid \neg C)P(\neg C) = 0.0198 + 0.049 = 0.0688$$
$$P(C\mid +) = \frac{0.0198}{0.0688} \approx 0.29$$

양성이 나와도 실제로 암일 확률은 약 29%다. 사전 확률이 결과에 크게 영향을 준다.

**지도에 적용:** 한 칸 $c_i$가 장애물일 확률을, 지금까지의 모든 관측 $z_{1:t}$와 위치 $x_{1:t}$가 주어졌을 때로 정의한다. 이렇게 과거 전체를 반영하는 것이 베이지안 방식이다.
초기값은 모든 칸 0.5이다. 센서 정확도는 $P(\text{hit}\mid occ)=0.8$, 오검출은 $P(\text{hit}\mid free)=0.02$로 가정한다.

$$P_t(occ) = \frac{0.8\,P_{t-1}(occ)}{0.8\,P_{t-1}(occ) + 0.02\,(1-P_{t-1}(occ))}$$

| 관측 횟수 | 계산 | $P(occ)$ |
|---|---|---|
| 0 | 초기값 | 0.5 |
| 1 | 0.4 / (0.4 + 0.01) | ≈ 0.976 |
| 2 | 0.7805 / (0.7805 + 0.0005) | ≈ 0.999 |

장애물이 있는 칸은 계속 맞을수록 **1로 수렴**하고, 빈 칸은 **0으로 수렴**한다. 물체를 놓았다 치웠다 하면 확률이 중간에서 오르내린다. 이 구간이 "데이터 부족" Unknown이다.

### 2.5 확률값 저장 방식과 Trinary

| 방식 | 장점 | 단점 |
|---|---|---|
| 확률 원본(float) | 디버깅할 때 정확히 볼 수 있음 | 데이터가 크고, 곱셈을 반복하면 언더플로우 |
| 로그 공간(log-odds) | 아주 작은 확률도 표현, 곱셈이 덧셈이 되어 빠름 | 여전히 실수 |
| 정수화(×100) | 8비트에 들어갈 만큼 가벼움 | 정밀도 손실 |
| **Trinary (최종)** | 3개 값으로 분류만 함, 노이즈에 강함 | 확률 정보는 버림 |

Trinary는 임계값 두 개로 3분류한다.

- $p >$ `occupied_thresh` → **100** (검정, 장애물)
- $p <$ `free_thresh` → **0** (흰색, 빈 공간)
- 그 사이 → **-1** (회색, Unknown)

`-1`을 쓰기 때문에 `uint8`(0~255)이 아니라 **`int8`(-128~127)**을 쓴다. 0.87이든 0.86이든 결과가 같으므로 작은 노이즈에 흔들리지 않는다. 목적이 수치가 아니라 **분류**이기 때문이다.

### 2.6 지도 파일: `.pgm` + `.yaml`

- **`.pgm`(Portable Gray Map)**: Trinary 값을 흰색·검정·회색으로 렌더링한 지도 이미지.
- **`.yaml`**: 지도 설명서. 실제로 해석에 중요한 쪽이다.

```yaml
image: world_map.pgm       # 대응하는 이미지
mode: trinary              # 3분류 방식
resolution: 0.050          # 1픽셀 = 0.05m
origin: [-0.955, -2.077, 0]  # 이미지 좌측 하단 픽셀이 map 프레임에서 놓이는 (x, y, yaw)
negate: 0                  # 색 반전 여부
occupied_thresh: 0.65      # 이보다 크면 장애물
free_thresh: 0.196         # 이보다 작으면 빈 공간
```

지도 이미지의 원점은 일반적인 이미지와 달리 **좌측 하단**이다. 오른쪽 위로 갈수록 x, y가 커진다. `origin`은 TF처럼 "이 지도를 `map` 프레임의 어디에, 몇 도 돌려서 놓을지"를 정한다.

### 2.7 SLAM 사이클: 예측 → 보정 → 매핑

전제는 두 가지다. 로봇은 **텔레포트하지 않고**(납치 문제 제외), **초기 포즈(위치·방향)를 알고 시작한다.**

1. **예측(Prediction)**: 휠·LiDAR·IMU 오도메트리로 포즈를 예측한다. 업데이트 없이 예측만 하면 불확실성(RViz의 원 = 위치, 원뿔 = 방향)이 계속 커진다.
2. **보정(Update)**: Scan-to-Map 매칭(최적화)으로 포즈를 보정한다. **지도가 있어야만 보정할 수 있다.**
3. **매핑(Mapping)**: **보정한 위치에서** 지도를 이어 그린다.

매핑을 보정보다 먼저 하면, 틀린 위치에서 그린 지도와 대조하게 되어 오차를 바로잡을 수 없다. 그래서 순서는 **예측 → 보정 → 매핑**이다.

- 예측은 빠르고 보정은 비싸다. 보정 주기는 대략 1~10Hz이다. RViz에서 로봇이 가다가 순간이동하듯 보정되는 모습이 이것이다.
- "Simultaneous"는 실제로 동시 실행한다는 뜻이 아니다. **한 틱(루프 한 바퀴) 안에서** 위치 추정과 매핑이 모두 끝나야 한다는 뜻이다. 다음 틱으로 넘어가면 SLAM이 아니라 **재구성(Reconstruction)**이다.

### 2.8 Front-end / Back-end, Factor Graph, Loop Closure

- **Front-end**: 센서 데이터로 포즈를 추정한다(ICP 같은 스캔 매칭). 그 결과를 그래프로 만든다.
  - **노드(state)**: 로봇 포즈, 랜드마크
  - **엣지(factor)**: 이동(motion edge), 관측(observation edge)
- **Back-end**: 그래프 전체를 최적화한다.
- **Loop Closure**: 한 바퀴 돌아 "와 본 곳"에 도착하면, 추정 위치가 가깝고 보이는 장면도 같다는 근거로 고리를 닫는다. 이렇게 누적 오차를 한 번에 해소한다. 특히 코너에서 회전할 때 오차가 크게 쌓인다.

### 2.9 Localization 실패 원인

- **대칭 구조**: turtlebot3_world는 대칭이라, 초기 포즈를 반대로 주면 파티클이 반대쪽에 수렴해 실패한다(로컬 미니마). 방향을 반대로 잡는 경우가 가장 나쁘다. 비대칭인 dqn_stage4나 커스텀 월드에서는 잘못된 초기 포즈에서도 회복했다.
  해결책: 랜드마크 추가, 정확한 초기 포즈.
- **고속 주행과 고속 회전**: 오차가 크게 커진다.
- **센서 노이즈**: `model.sdf`에서 LiDAR `stddev`를 0.01 → 0.3으로 키우자 스캔과 지도가 크게 흐트러졌다. Gazebo는 마찰과 센서 노이즈까지 모델 파일로 흉내 낸다.

### 2.10 센서 퓨전과 EKF

센서 측정값은 정답(ground truth)이 아니라 **노이즈가 섞인 관측값**이다. 센서마다 역할과 오차가 다르므로 **서로 잔소리를 하게 해서** 더 정확한 추정을 만드는 것이 센서 퓨전이다.

- **벽에 막힌 상황**: 엔코더는 바퀴가 돌고 있으니 계속 전진 중이라고 믿는다. LiDAR는 앞에 벽이 계속 같은 거리에 보이니 "벽도 나와 함께 움직인다"고 착각해 지도가 망가진다. IMU는 충돌 순간 가속도가 튀는 것을 감지해 정지를 알릴 수 있다.
- **KF와 EKF**: KF는 선형 모델과 가우시안 노이즈만 다룬다. **EKF**는 비선형 모델을 미분(자코비안)으로 선형화한 뒤 KF를 적용한다.
- **EKF와 AMCL의 역할 분담**: EKF는 높은 주기로 휠 오돔 + IMU를 융합해 `odom → base_footprint`를 낸다. AMCL은 낮은 주기로 Scan-to-Map을 해서 `map → odom`을 낸다.
- **한계**: IMU는 충돌 순간에만 감속을 알리고, 정지한 뒤에는 가속도가 0이라 "등속 운동 중"과 구분하지 못한다. 그래서 단순 융합만으로는 큰 개선이 없었다. 대신 slam_toolbox의 보정 주기를 높여 **LiDAR가 더 자주 잔소리하게** 하면 지도가 덜 망가진다(4.4절).

### 2.11 Launch 파일 해석과 `glob`

`turtlebot3_world.launch.py`를 읽어 보면 다음 순서로 동작한다.

1. `get_package_share_directory()`로 패키지 share 경로(`/opt/ros/jazzy/share/turtlebot3_gazebo`)를 얻는다.
2. `os.path.join()`으로 `worlds/turtlebot3_world.world`의 경로를 만든다.
3. Gazebo 서버와 클라이언트를 실행하고, `robot_state_publisher`를 실행한다.
4. 같은 폴더의 `spawn_turtlebot3.launch.py`를 include한다. 이 파일은 `models/turtlebot3_burger/model.sdf`로 로봇을 생성하고, `turtlebot3_burger_bridge.yaml`로 ROS–Gazebo 토픽을 연결한다.

`setup.py`의 `glob('launch/*.launch.py')`는 패턴(와일드카드 `*`)에 맞는 파일 목록을 리스트로 만든다.

| 방식 | 장점 | 단점 |
|---|---|---|
| 파일명 직접 나열 | 무엇이 설치되는지 정확히 보여서 디버깅이 쉬움 | 파일이 많으면 번거로움 |
| `glob` | 간편함 | 백업 파일이나 수정 중인 파일까지 포함될 수 있음 |

---

## 3. 핵심 기술

### 3.1 SLAM 원클릭 launch (`5_slam/launch/slam.launch.py`)

명령 5개를 하나로 묶었다.

| 순서 | 액션 | 내용 |
|---|---|---|
| 1 | `SetEnvironmentVariable` | `TURTLEBOT3_MODEL=burger`. 다른 PC에서도 동작하도록 launch 안에서 지정 |
| 2 | `IncludeLaunchDescription` | `turtlebot3_gazebo/launch/turtlebot3_world.launch.py` |
| 3 | `IncludeLaunchDescription` | `slam_toolbox/launch/online_async_launch.py` |
| 4 | `ExecuteProcess` | `rviz2 -d ~/.rviz2/slam.rviz` (저장해 둔 RViz 설정) |
| 5 | `ExecuteProcess` | 새 터미널에서 `ros2 run 3_lidar simple_yaw_oa` (11/28 회피 주행 코드) |

주행을 멈추려면 새로 뜬 터미널을 닫는다. 다만 마지막 명령이 남아 있어 로봇이 계속 전진하므로, 바로 0 속도를 publish해야 한다.

`random_motion.py`는 0.2초마다 `linear.x = 0.3`, `angular.z = uniform(-2.5, 1.8)`을 `/cmd_vel`(TwistStamped)로 보낸다.

### 3.2 커스텀 월드 (`6_gazebo`)

- `turtlebot3_world.launch.py`를 `launch/my_world.launch.py`로 복사했다. 그리고 `world` 경로만 **내 패키지**로 바꿨다.
  ```python
  world = os.path.join(get_package_share_directory('6_gazebo'), 'worlds', 'custom.world')
  ```
- `custom.world`는 강사님이 제공한 `sample_code/ROS/worlds/custom_world.world`다. XML(SDF) 형식이고, 대칭을 피하도록 코너마다 다른 장애물을 배치했다.
- `setup.py`의 `data_files`에 `launch/`와 `worlds/` 두 폴더를 등록해야 install의 share 폴더에 복사된다.

### 3.3 센서 퓨전 (`7_sensor_fusion`)

- `config/ekf.yaml`: `robot_localization/params/ekf.yaml`을 가져와 수업가이드 31번 내용으로 바꾼다.

  | 입력 | 사용하는 값 | 이유 |
  |---|---|---|
  | `odom0: /odom` | x, y 위치와 vx, vy | Z, roll, pitch, yaw는 쓰지 않음 (회전은 IMU에 맡김) |
  | `imu0: /imu` | yaw 각속도(vyaw)와 x 선가속도(ax) | 절대 각도는 쓰지 않음(나침반 없음). ax로 멈춤과 감속을 감지 |

  - `two_d_mode: true`: 평면 주행
  - `imu0_remove_gravitational_acceleration: true`: 중력 가속도 성분 제거
  - `use_control: false`: 벽에 막혀도 전진 명령이 계속 나오면 EKF가 명령을 믿고 전진 중이라고 판단하므로 끈다.
- `launch/sensor_fusion_slam.launch.py`: 5번 launch에 `robot_localization`의 `ekf_node`를 추가했다. EKF가 정제한 오도메트리를 SLAM이 받도록, **Gazebo 다음, slam_toolbox 앞**에 둔다.
- EKF가 `odom` TF를 발행하므로 Gazebo 쪽 발행은 막아야 **중복 발행**이 없다(아래 시스템 파일 수정 ①-3, ②).

### 3.4 설정 파일 커스터마이즈 (`8_custom_config`)

`/opt`의 파일을 직접 고치면 다른 실습과 다른 사용자에게 영향을 주고, 저장소에 남지 않아 재현할 수 없다. 그래서 필요한 파일을 **내 패키지로 복사**하고 경로를 내 패키지로 바꿨다.

```
custom_slam.launch.py                 (원클릭 실행, 5_slam/slam.launch.py 기반)
 ├─ my_world_edit.launch.py           (← turtlebot3_world.launch.py)
 │    ├─ 6_gazebo/worlds/custom.world
 │    └─ spawn_my_burger.launch.py    (← spawn_turtlebot3.launch.py)
 │         └─ 8_custom_config/models/turtlebot3_burger/model.sdf
 ├─ online_async_custom.launch.py     (← slam_toolbox/online_async_launch.py)
 │    └─ 8_custom_config/config/mapper_params_online_async.yaml
 ├─ rviz2 -d ~/.rviz2/slam.rviz
 └─ ros2 run 3_lidar simple_yaw_oa
```

| 파일 | 원본 | 수정한 부분 |
|---|---|---|
| `custom_slam.launch.py` | `5_slam/slam.launch.py` | 2번 Gazebo include를 `8_custom_config/my_world_edit`로, 3번 SLAM include를 `8_custom_config/online_async_custom`으로 변경 |
| `my_world_edit.launch.py` | `turtlebot3_world.launch.py` | `launch_file_dir2 = 8_custom_config/launch`를 **추가**(기존 `launch_file_dir`는 `robot_state_publisher`에 계속 사용), 스폰을 `launch_file_dir2`의 `spawn_my_burger`로 변경 |
| `spawn_my_burger.launch.py` | `spawn_turtlebot3.launch.py` | `model.sdf` 경로를 `8_custom_config/models/...`로 변경 |
| `online_async_custom.launch.py` | `online_async_launch.py` | `slam_params_file` 기본값을 `8_custom_config/config/...`로 변경 |
| `config/mapper_params_online_async.yaml` | slam_toolbox config | `resolution: 0.05`, `minimum_time_interval: 0.1`, `minimum_travel_distance: 0.05`, `minimum_travel_heading: 0.05` |
| `models/turtlebot3_burger/model.sdf` | turtlebot3_gazebo models | LiDAR `stddev: 0.01` |

- 이번 패키지에서는 시간이 부족해 **센서 퓨전을 쓰지 않았다**. 그래서 `model.sdf`에 IMU 플러그인과 `publish_odom_tf: false`를 넣지 않았고, Gazebo가 `odom` TF를 그대로 발행한다.
- 파일 이름을 바꾸는 것만으로는 안 된다. **그 파일을 찾는 경로(`get_package_share_directory`, `os.path.join`)를 함께 바꿔야** 내 파일이 실행된다.
- `setup.py`는 `glob`으로 `launch/*.launch.py`, `config/*.yaml`, `models/turtlebot3_burger/*`를 한 번에 등록했다.

---

## 4. 실험 과정

### 4.1 지도 작성과 저장
1. Gazebo(turtlebot3_world)와 RViz를 실행했다. RViz에 RobotModel, LaserScan(QoS Best Effort, 크기 0.02), TF, Map(`/map`)을 추가했다. Fixed Frame에 `map`을 직접 입력하면 처음엔 에러가 나는데, 정상이다. 설정을 `~/.rviz2/slam.rviz`로 저장해 이후에는 Recent에서 불러왔다.
2. `ros2 launch slam_toolbox online_async_launch.py`를 실행하자 `map` 프레임과 `/map` 토픽이 생겨 에러가 사라졌다.
3. 회피 주행 코드로 맵을 돌며 지도를 완성했다.
4. `ros2 run nav2_map_server map_saver_cli -f $HOME/robot_navigation/colcon_ws/map/world_map`으로 `.pgm`과 `.yaml`을 저장했다.

### 4.2 해상도 비교
`mapper_params_online_async.yaml`의 `resolution`을 0.2 → 0.01로 바꿔 가며 지도를 비교한 뒤, 0.05로 원상복구했다.

### 4.3 AMCL Localization
```bash
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=true
```
- RViz를 껐다 켜면 지도가 안 보였다. `ros2 topic list`와 `ros2 topic info /map`으로 확인하니 발행과 구독은 모두 정상이었다.
- ParticleCloud는 QoS를 **Best Effort**로 바꿔야 보였다.
- **2D Pose Estimate**로 일부러 틀린 초기 포즈를 주고, turtlebot3_world와 dqn_stage4에서 수렴하는 모습을 비교했다.

### 4.4 노이즈, 커스텀 월드, 센서 퓨전, 커스텀 설정
1. `model.sdf`의 LiDAR `stddev`를 0.3으로 바꾸고 `5_slam` launch로 지도 왜곡을 확인했다. 그다음 백업으로 복구했다.
2. `6_gazebo`를 만들고 `ros2 launch 6_gazebo my_world.launch.py`로 커스텀 월드를 실행했다.
3. `7_sensor_fusion`을 만들었다. IMU 추가, EKF 설정, Gazebo의 odom TF 차단을 한 뒤 `sensor_fusion_slam.launch.py`를 실행했다.
4. slam_toolbox의 `minimum_*` 3개 값을 낮춰 보정 주기를 높였다.
5. `8_custom_config`를 만들어 위 설정들을 내 패키지로 옮겼다. 그리고 `ros2 launch 8_custom_config custom_slam.launch.py` 하나로 커스텀 월드 SLAM을 실행했다.

---

## 5. 결과 및 분석

### 결과
- `map/world_map.pgm`·`.yaml` (turtlebot3_world, 0.05m)과 `map/custom_world.pgm`·`.yaml` (커스텀 월드, 0.05m)을 저장했다.
- 해상도 0.01m 지도는 0.05m보다 칸 수가 25배 많아 훨씬 촘촘하지만, 계산이 느려졌다. ROS에서는 0.05m가 기본이자 적당한 값이다.
- turtlebot3_world에서 초기 포즈를 반대로 주자 AMCL이 반대쪽에 수렴해 **Localization에 실패했다**(대칭 구조). dqn_stage4에서는 원기둥 같은 비대칭 단서 덕분에 두 가설로 좁혀졌다가 실제 위치로 수렴했다.
- `8_custom_config`의 launch 파일 하나로 커스텀 월드, 로봇 스폰, SLAM, RViz, 주행이 모두 실행됐다.

### 잘 안 된 점과 원인
- **커스텀 월드 대신 turtlebot3_world가 열림**: `my_world.launch.py`의 `world` 경로가 아직 `turtlebot3_gazebo`를 가리키고 있었다. 경로를 `6_gazebo/worlds/custom.world`로 바꾸고, 다시 빌드하고, 남아 있던 Gazebo 프로세스를 종료하자 해결됐다.
- **`/opt` 파일 저장 실패**: 관리자 권한이 필요한 폴더였다. `sudo nano`로 열어야 한다.
- **센서 퓨전 효과가 거의 없음**: IMU는 충돌 순간에만 감속을 알리고, 정지한 뒤에는 가속도가 0이라 "정지"와 "등속 운동"을 구분하지 못한다. 충격 감지와 LiDAR 비교를 묶는 별도 로직이 필요하다.

### 보완할 점
- 휠 오돔에 대한 신뢰를 줄이고, 충돌을 감지하면 LiDAR 스캔 매칭 가중치를 높이는 방식을 설계해 볼 수 있다.
- `spawn_my_burger.launch.py`는 브리지 설정을 아직 `turtlebot3_gazebo/params`에서 읽는다. 패키지에 복사해 둔 `config/turtlebot3_burger_bridge.yaml`을 쓰도록 경로를 바꾸면, `/opt` 의존성을 더 줄일 수 있다.

---

## 6. 파일 구조

```
261205/
├── 5_slam/
│   ├── 5_slam/random_motion.py
│   ├── launch/slam.launch.py
│   └── setup.py
├── 6_gazebo/
│   ├── launch/my_world.launch.py
│   ├── launch/slam.launch.py
│   ├── worlds/custom.world
│   └── setup.py
├── 7_sensor_fusion/
│   ├── config/ekf.yaml
│   ├── launch/sensor_fusion_slam.launch.py
│   └── setup.py
├── 8_custom_config/
│   ├── config/  (ekf.yaml, mapper_params_online_async.yaml, turtlebot3_burger_bridge.yaml)
│   ├── launch/  (custom_slam, my_world_edit, spawn_my_burger, online_async_custom, sensor_fusion_slam)
│   ├── models/turtlebot3_burger/  (model.sdf, model.config, model-1_4.sdf)
│   └── setup.py
└── map/
    ├── world_map.pgm / .yaml      (turtlebot3_world, 0.05m)
    └── custom_world.pgm / .yaml   (커스텀 월드, 0.05m)
```

`8_custom_config`는 world 파일을 `6_gazebo`에서 가져오므로 **`6_gazebo`를 함께 빌드해야 실행된다.**

---

## 7. 실행 방법

### 의존성
```bash
sudo apt install ros-jazzy-turtlebot3-gazebo ros-jazzy-slam-toolbox ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-robot-localization
export TURTLEBOT3_MODEL=burger
```

### 빌드
```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 5_slam 6_gazebo 7_sensor_fusion 8_custom_config
source install/setup.bash
```

### 실행
```bash
# 지도 작성
ros2 launch 5_slam slam.launch.py
ros2 run nav2_map_server map_saver_cli -f $HOME/robot_navigation/colcon_ws/map/world_map

# AMCL Localization
ros2 launch turtlebot3_gazebo turtlebot3_world.launch.py
ros2 launch nav2_bringup bringup_launch.py map:=$HOME/robot_navigation/colcon_ws/map/world_map.yaml use_sim_time:=true

# 커스텀 월드
ros2 launch 6_gazebo my_world.launch.py

# 센서 퓨전 SLAM (아래 시스템 파일 수정 ①~③ 필요)
ros2 launch 7_sensor_fusion sensor_fusion_slam.launch.py

# 커스텀 설정 SLAM (/opt 수정 없이 동작)
ros2 launch 8_custom_config custom_slam.launch.py
```

`5_slam`, `7_sensor_fusion`, `8_custom_config`의 launch는 RViz 설정 `~/.rviz2/slam.rviz`와 `3_lidar` 패키지의 `simple_yaw_oa` 노드가 있어야 한다.

### 시스템 파일 수정 사항 (재현 필수)

> 아래 파일들은 ROS2 설치 폴더(`/opt/ros/jazzy`)에 있어 이 저장소에 포함되지 않는다.
> 같은 결과를 재현하려면 **아래 순서대로 백업한 뒤 수정**해야 하며, 관리자 권한(`sudo`)이 필요하다.
> 실습이 끝나면 맨 아래 **원상복구** 명령으로 되돌린다.
> (`8_custom_config`는 이 파일들을 패키지 안에 복사해 쓰므로, 이 수정 없이도 동작한다.)

#### ① TurtleBot3 Burger 로봇 모델 (`model.sdf`)
- **전체 경로**
  `/opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf`
- **백업**
  ```bash
  sudo cp /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf \
          /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf.backup
  ```
- **열기**
  ```bash
  sudo nano /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
  ```
- **수정 1 — LiDAR 노이즈** (`<sensor name="hls_lfcd_lds">` → `<lidar>` → `<noise>`)
  ```xml
  <stddev>0.01</stddev>   <!-- 노이즈 실험 때는 0.3 -->
  ```
- **수정 2 — IMU 활성화** (`<link name="imu_link">` → `<sensor name="tb3_imu">` 안, `<topic>imu</topic>` 아래에 3줄 추가)
  ```xml
  <gz_frame_id>imu_link</gz_frame_id>
  <plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu">
  </plugin>
  ```
- **수정 3 — Gazebo의 odom TF 발행 차단** (`<plugin name="gz::sim::systems::DiffDrive">` 안, `<odom_publisher_frequency>` 아래에 추가)
  ```xml
  <publish_odom_tf>false</publish_odom_tf>
  ```
  → EKF가 `odom → base_footprint` TF를 발행하므로, Gazebo와 **중복 발행**되지 않게 막는다.

#### ② TurtleBot3 Gazebo–ROS 브리지 설정 (`turtlebot3_burger_bridge.yaml`)
- **전체 경로**
  `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml`
- **백업**
  ```bash
  sudo cp /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml \
          /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml.backup
  ```
- **열기**
  ```bash
  sudo nano /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
  ```
- **수정 — `tf` 브리지 블록 5줄 주석 처리** (`# gz topic published by DiffDrive plugin` 아래)
  ```yaml
  #- ros_topic_name: "tf"
  #  gz_topic_name: "tf"
  #  ros_type_name: "tf2_msgs/msg/TFMessage"
  #  gz_type_name: "gz.msgs.Pose_V"
  #  direction: GZ_TO_ROS
  ```
  → ①의 수정 3과 함께, Gazebo 쪽 odom TF가 ROS로 넘어오지 않게 한다.

#### ③ SLAM Toolbox 파라미터 (`mapper_params_online_async.yaml`)
- **전체 경로**
  `/opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml`
- **백업**
  ```bash
  sudo cp /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml \
          /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml.backup
  ```
- **열기**
  ```bash
  sudo nano /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
  ```
- **수정 1 — 지도 해상도**
  ```yaml
  resolution: 0.05
  ```
- **수정 2 — 스캔 매칭(보정) 주기 강화**
  ```yaml
  minimum_time_interval: 0.1     # 0.5 -> 0.1  (최소 0.1초마다 보정)
  minimum_travel_distance: 0.05  # 0.5 -> 0.05 (0.05m만 이동해도 보정)
  minimum_travel_heading: 0.05   # 0.5 -> 0.05 (0.05rad만 회전해도 보정)
  ```

#### ④ EKF 원본 파라미터 (복사만, 수정 없음)
```bash
cp /opt/ros/jazzy/share/robot_localization/params/ekf.yaml ~/robot_navigation/colcon_ws/src/7_sensor_fusion/config
```

| 파일 | 수정 내용 | 목적 |
|---|---|---|
| `model.sdf` | LiDAR `stddev` 0.01 | 센서 노이즈 설정 |
| `model.sdf` | IMU `gz_frame_id`, plugin 추가 | `/imu` 토픽 발행 |
| `model.sdf` | `publish_odom_tf` false | odom TF 중복 방지 (EKF 사용) |
| `turtlebot3_burger_bridge.yaml` | `tf` 브리지 주석 처리 | odom TF 중복 방지 |
| `mapper_params_online_async.yaml` | `resolution`, `minimum_*` 수정 | 지도 해상도, 보정 빈도 |

#### 원상복구
```bash
sudo mv /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf.backup \
        /opt/ros/jazzy/share/turtlebot3_gazebo/models/turtlebot3_burger/model.sdf
sudo mv /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml.backup \
        /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml
sudo mv /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml.backup \
        /opt/ros/jazzy/share/slam_toolbox/config/mapper_params_online_async.yaml
```
