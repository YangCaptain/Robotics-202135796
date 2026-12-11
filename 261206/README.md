# 2026.12.06 — Nav2 자율주행, Lifecycle, Costmap, 경로 계획(Dijkstra/A*), Local Planner(MPPI), Behavior Tree

## 1. 개요

Day 8에서는 드디어 **Nav2(Navigation2)**로 자율주행을 했다. 지도 위에서 목표 지점을 찍으면, 로봇이 경로를 계획하고 장애물을 피해 이동한다. 처음에는 목표를 찍어도 로봇이 움직이지 않았는데, 로그와 토픽 정보로 원인(`cmd_vel` 메시지 타입 불일치)을 찾아 설정 파일을 고쳐 해결했다.

이어서 Nav2가 안전한 경로를 짜기 위해 쓰는 **Costmap**을 RViz로 확인하고, `nav2_params.yaml`의 `robot_radius`·`inflation_radius`를 바꿔 가며 Costmap의 변화를 관찰했다. 이론으로는 다음을 정리했다.
- Global Planner: Dijkstra, A*
- Local Planner: Pure Pursuit, DWB, TEB, MPPI와 Critic
- 행동 결정: FSM, Behavior Tree

| 패키지 | 내용 |
|---|---|
| `9_navigation` | 8번 패키지의 월드·스폰 launch와 모델을 가져오고, 브리지 설정의 `cmd_vel` 타입을 고쳐 Nav2와 Gazebo를 연결 |
| `10_costmap` | `nav2_bringup`의 `bringup_launch.py`와 `nav2_params.yaml`을 내 패키지로 가져와 Costmap 파라미터 튜닝 |

전날과 마찬가지로, **설정 값을 `/opt`가 아닌 내 패키지에서 관리**하는 것이 핵심이다. 이유는 두 가지다.
1. 설정이 내 컴퓨터에만 있으면 다른 컴퓨터에 배포할 수 없다.
2. 시스템을 업데이트하면 `/opt`의 설정이 원래대로 덮어써진다.

---

## 2. 이론적 배경

### 2.1 Nav2와 4개의 액션 서버

Nav2는 지도 위에 목표 좌표를 찍으면 경로를 계획하고, 움직이는 장애물을 피하면서 경로를 다시 계산해 목적지까지 가는 패키지다. 벽에 부딪히지 않는 것뿐 아니라 **아슬아슬하게 지나가는 것까지 피하는 것**이 목표다.

Nav2는 **서버들 간의 액션(Action) 통신**과 **Behavior Tree**로 동작한다. 액션은 서비스와 달리 시간이 오래 걸리는 작업을 맡기고, 진행 중에 **피드백**을 받으며, 끝나면 **성공 여부**를 받는 통신 방식이다.

| 액션 서버 | 역할 |
|---|---|
| `planner_server` | **Planner**: 지도를 보고 전역 경로를 계획 |
| `controller_server` | **Controller**: 경로를 따라가도록 선속도·각속도 명령(`cmd_vel`)을 계산 |
| `behavior_server` | **Recovery Action**: 길을 잃거나 경로를 못 찾을 때 회복 행동(Spin, BackUp, Wait 등) |
| `bt_navigator` | **총괄**: Behavior Tree로 위 서버들을 언제, 어떤 순서로 쓸지 결정 |

**왜 노드 하나로 만들지 않고 4개로 나누는가?** 자율주행은 위험하다. 실제 자동차라면 사람이 다칠 수 있다. 그래서 역할을 나눠 우선순위를 두고 서로 견제하게 한다. 예를 들어 경로가 아직 계획되지 않았는데 Controller가 속도 명령을 내리면 안 된다.

### 2.2 Bringup

**Bringup**은 꺼져 있던 시스템의 전원을 켜고, 설정을 읽고, 필요한 리소스를 모두 준비해서 사용자가 바로 쓸 수 있는 상태로 만드는 것을 말한다. `nav2_bringup`의 `bringup_launch.py`는 map_server, AMCL(localization), 4개의 액션 서버 등을 한 번에 실행한다. 전날 AMCL을 따로 실행하지 않고 `nav2_bringup`으로 실행했던 이유도, bringup 안에 AMCL이 포함되어 있기 때문이다.

### 2.3 Lifecycle Node

Nav2 서버들은 **Lifecycle Node**로, 생명 주기를 명시적으로 관리한다. 어떤 서버가 준비 중인지, 일하는 중인지를 확실히 통제해서 안전을 보장하기 위함이다.

| 상태 | 의미 | 비유 |
|---|---|---|
| Unconfigured | 노드가 막 생성되어 메모리에만 올라간 대기 상태 | 잠에서 막 깸 |
| Inactive | 설정을 읽고 메모리를 할당했지만 아직 동작하지 않음 | 출근 준비를 마치고 앉아 있음 |
| Active | 실제로 동작(내비게이션 수행) | 사무실에서 일하는 중 |
| Finalized | 종료 전 메모리와 리소스를 모두 반납 | 퇴근해서 잘 준비까지 마침 |

전이는 `configure`(Unconfigured → Inactive), `activate`(Inactive → Active), `deactivate`, `cleanup`, `shutdown`, `destroy` 순서로 일어난다. Nav2를 `Ctrl+C`로 끌 때 오래 걸리는 이유는, 각 노드가 이 단계를 차례로 밟으며 리소스를 반납하기 때문이다.

### 2.4 Global/Local Planner와 Path

| 용어 | 의미 |
|---|---|
| **Global Path** (전역 경로) | 지도를 보고 시작점부터 끝점까지 계획한 전체 경로 |
| **Global Planner** | Global Path를 만드는 것. Global Costmap을 사용하며, 연산량이 커서 낮은 주기로 실행 |
| **Local Path** | 로봇 주변만 보고 장애물을 피하며 실제로 따라갈 짧은 경로 |
| **Local Planner** (= Controller, Local Controller) | Global Path를 최대한 따르되, Local Costmap으로 실시간 회피를 하며 모터 명령을 생성. 높은 주기로 실행 |

Global Path는 "이렇게 가면 된다"는 **가이드**일 뿐, 로봇에 명령을 내리지 않는다. 실제 명령은 Controller가 내린다. 움직이는 장애물(사람 등)은 Global Planner가 고려하지 않으므로, Local Planner가 빠르게 반응해야 한다.

### 2.5 Costmap

**Costmap(비용 지도)**은 각 칸이 얼마나 위험한지를 비용으로 나타낸 2차원 격자다. 비용이 싸면 안전하고 비싸면 위험하다. Planner는 비용이 낮은 쪽으로 경로를 짠다.

Occupancy Grid는 Trinary(0/100/-1, `int8`)였지만, Costmap은 칸마다 **`uint8`(0~255)** 비용을 갖는다. 또한 **로봇 크기와 안전거리**를 반영한다.

| 값 | 이름 | 의미 |
|---|---|---|
| 255 | `NO_INFORMATION` | 미관측 영역. Global Planner는 기본적으로 이 영역을 가로지르지 않으려 함 |
| 254 | `LETHAL_OBSTACLE` | 지도상 실제 장애물. 로봇 중심이 여기에 가면 100% 충돌 |
| 253 | `INSCRIBED_INFLATED_OBSTACLE` | 내접 장애물 영역. 벽은 아니지만 로봇 **중심**이 여기 오면 로봇 반지름 때문에 반드시 충돌하는 영역 |
| 252 ~ 1 | 팽창 영역 (Inflation) | 장애물에서 멀어질수록 비용이 점점 낮아지는 그라데이션 |
| 0 | `FREE_SPACE` | 비용 없이 자유롭게 이동 가능 |

**Costmap Layer**: Costmap은 여러 레이어를 겹쳐 만든다.

| 레이어 | 정보 출처 | 역할 |
|---|---|---|
| Static Layer | 저장한 지도 | 고정된 장애물 |
| Obstacle Layer | 센서(LiDAR) | 지도에 없던 새 장애물을 실시간 반영. 주로 Global Costmap에 사용 |
| Voxel Layer | 센서 (3D) | Obstacle Layer의 3D 버전. 로봇 높이와 비교해 책상 밑처럼 지나갈 수 있는 공간까지 판단. 주로 Local Costmap에 사용 |
| Inflation Layer | 위 레이어 결과 | 로봇 반지름과 안전거리를 반영해 장애물 주변을 팽창 |

`clearing: true`는 사라진 장애물을 지워 유령 장애물을 막고, `marking: true`는 새 장애물을 표시한다. 둘 중 하나라도 `false`면 장애물이 사라져도 남아 있거나, 새 장애물을 인식하지 못한다.

**Global Costmap과 Local Costmap 비교**

| 구분 | Global Costmap | Local Costmap |
|---|---|---|
| 범위 | 지도 전체 | 로봇을 따라다니는 작은 사각형 (Rolling Window, 이 설정에서는 3m × 3m) |
| 기준 프레임 | `map` | 로봇 기준 (`odom`) |
| 사용처 | Global Planner | Local Planner (Controller) |
| 갱신 | 느림 | 빠름 (범위가 작아야 연산이 감당됨) |

두 Costmap은 `robot_radius`와 `inflation_radius`를 **서로 다르게** 설정할 수 있다. 예를 들어 Global은 크게 잡아 보수적인 경로를 짜고, Local은 실제 크기에 가깝게 잡아 좁은 틈을 민첩하게 빠져나가게 할 수 있다.

### 2.6 Global Planner 알고리즘: Dijkstra vs A*

| | Dijkstra | A* |
|---|---|---|
| 평가 함수 | $f(n) = g(n)$ | $f(n) = g(n) + h(n)$ |
| $g(n)$ | 시작점부터 n까지 실제 이동 비용 | 같음 |
| $h(n)$ | 사용 안 함 | n부터 목표까지의 예상 비용 (Heuristic) |
| 탐색 방식 | 모든 방향으로 넓게 탐색 (BFS 계열) | 목표 방향 위주로 탐색 |
| 최적성 | 항상 최단 경로 | 휴리스틱에 따라 덜 최적일 수 있음 |
| 연산량, 메모리 | 큼 | 작음 |

휴리스틱으로는 맨해튼 거리 $|x_b-x_a|+|y_b-y_a|$나 유클리드 거리 $\sqrt{(x_b-x_a)^2+(y_b-y_a)^2}$를 쓴다. 격자 지도에서는 칸 수를 세는 **맨해튼 거리**를 주로 쓴다. 실제 Nav2에서는 한 칸 이동 비용 대신 **Costmap 비용의 합**을 최소화한다.

Nav2에서는 `planner_server`의 `use_astar`로 선택한다(`false`면 Dijkstra, `true`면 A*).

### 2.7 Frontier Exploration (탐험)

지도에 미관측 영역(255)이 많으면 Global Planner는 그곳으로 경로를 짜지 않는다. 그래서 **빈 공간과 미관측 영역이 맞닿은 경계(Frontier)**를 목표로 이동한다. 이동하면 새 영역이 관측되고, 다시 새 Frontier로 이동하기를 반복해 지도를 넓힌다.

핵심은 **어떤 Frontier를 고르느냐**다. 가장 가까운 곳, 미관측 영역이 밀집한 곳, 새로 밝혀낼 정보량(비용 함수) 등으로 우선순위를 정한다.

### 2.8 Pure Pursuit: 곡률과 바퀴 속도

로봇 위치를 원점으로, 바라보는 방향을 x축으로 좌표를 변환한다(이동과 회전 제거). 그러면 경로 위 **Lookahead Point** $(x, y)$까지 가는 원호의 곡률은 다음과 같다.

$$\kappa = \frac{2y}{x^2 + y^2}$$

부호의 의미: $\kappa > 0$이면 왼쪽 회전, $\kappa < 0$이면 오른쪽 회전, $\kappa = 0$이면 직진이다.

선속도 $v$를 상수(0 또는 최대값)로 두면 각속도는 $\omega = v\kappa$로 바로 계산된다. 차동 구동에서 바퀴 사이 거리를 $L$이라 하면, 좌우 바퀴 속도는 다음과 같다.

$$v_R = v + \frac{\omega L}{2}, \qquad v_L = v - \frac{\omega L}{2}$$

ROS와 Gazebo는 $(v, \omega)$로 명령하지만, 마이크로컨트롤러는 **바퀴별 속도**로 모터를 제어한다. 그래서 이 변환이 필요하다.

**Lookahead Distance 선택**
- **너무 짧으면**: 가까운 점만 보고 계속 꺾어서 지그재그로 삐걱거린다.
- **너무 길면**: 먼 점을 향해 곧장 가려 해서 코너를 가로지르고, 벽을 뚫고 가려 한다. U자 커브에서 특히 심하다.
- **해결책**: Lookahead 방향 벡터가 진행 방향과 크게 어긋나는지 검사하거나, **Adaptive Lookahead**(경로 곡률이 크면 짧게, 완만하면 길게)를 쓴다.

### 2.9 Local Planner 알고리즘: DWB, TEB, MPPI

| 알고리즘 | 방식 | 특징 |
|---|---|---|
| **DWA / DWB** | 가능한 $(v, \omega)$ 조합을 샘플링하고, 짧은 미래만 시뮬레이션해서 가장 좋은 조합 선택 | **탐욕적(Greedy) 탐색**이라 Local Minima에 잘 빠짐. ROS2 Humble까지 기본 |
| **TEB** | 경로를 장애물이 당기는 **고무줄**로 모델링. 탄성 때문에 불필요하게 돌아가지 않고, 양 끝이 당겨 최단 경로가 됨 | 비선형 최적화라 연산량이 많고 느림. 제자리 회전이 안 되는 자동차형(Ackermann) 로봇에 적합 |
| **MPPI** | **예측 제어**(속도 한계, 마찰, 관성 등 물리적 특성 반영)와 **확률적 시뮬레이션**(매 시뮬레이션에 노이즈 추가)으로 수천 개의 미래를 시뮬레이션 | 수학 계산 대신 병렬 시뮬레이션(GPU·CPU). 먼 미래까지 봐서 Greedy가 아님. 노이즈 덕분에 현실에서도 강건함. **Jazzy부터 기본** |

이 설정에서 MPPI는 `batch_size: 2000`개 시나리오를, `model_dt: 0.05`초 간격으로 `time_steps: 56`단계까지 시뮬레이션한다. 즉 $56 \times 0.05 = 2.8$초 앞까지 내다본다. 이 값들을 키우면 CPU·GPU 부하가 커진다.

### 2.10 MPPI Critic

Critic(평론가)들이 각 시나리오를 자기 담당 항목으로 채점하고, 점수를 합쳐 가장 좋은 시나리오를 고른다. 각 Critic의 비용은 다음과 같이 계산한다.

$$J = (\text{weight} \times \text{cost})^{\text{power}}$$

- `cost_weight`: 그 Critic의 중요도(가중치).
- `cost_power`: 기본 1이다. 위반을 엄격하게 벌하고 싶을 때 2~3으로 올린다.

| Critic | 감시 대상 | 값이 0이거나 너무 클 때 |
|---|---|---|
| `ConstraintCritic` | 물리적 한계 (최대 속도, 옆으로 게걸음 이동 불가 등) | 비현실적인 시나리오가 선택됨 |
| `CostCritic` | Costmap 비용 (안전성) | 벽에 바짝 붙음 |
| `GoalCritic` | 목표까지 거리 | 0이면 전진할 추진력이 없어서 목표 근처에서 시원찮게 멈춤 |
| `GoalAngleCritic` | 도착 시 yaw 각도 | 도착해서 원하는 방향으로 정렬하지 못함 |
| `PreferForwardCritic` | 전진 선호 | 0이면 후진을 마다하지 않음 |
| `PathFollowCritic` | Global Path와의 **거리** | 경로에서 멀리 벗어남 |
| `PathAlignCritic` | Global Path와의 **정렬 및 일치도** | 경로와 평행하지 않게 감 |
| `PathAngleCritic` | Lookahead 지점 방향(heading)을 향하는지 | 너무 크면 코너를 너무 짧게 돌아 벽을 긁음 |

`offset_from_furthest`는 MPPI가 가장 멀리 시뮬레이션한 지점에서 **몇 번째 인덱스 앞의 경로점**을 기준으로 삼을지를 정한다. Path 계열 Critic의 Lookahead 역할이다.

**중요한 점**: 하나의 주행 현상은 보통 **2~3개 Critic의 조합**으로 생긴다. 예를 들어 Path 계열 Critic과 `CostCritic`이 경로 추종과 안전거리를 두고 서로 당긴다. 그래서 튜닝할 때는 "어떤 Critic들을 어떻게 조합했기 때문에 이런 행동이 나왔다"는 식으로 설명해야 한다.

### 2.11 행동 결정: FSM vs Behavior Tree

**FSM(Finite State Machine)**은 상태(State)와 전이(Transition)로 행동을 표현한다. 11/28의 `simple_yaw_oa`가 바로 FSM이다. `MOVE` 상태에서 앞이 가까우면 `TURN`으로 전이하고, 다음 틱에 회전을 수행했다. 단점은 상태가 하나 늘 때마다 전이(선)가 **기하급수적으로** 늘어나 개발과 해석이 어려워진다는 것이다.

**Behavior Tree(BT)**는 트리 구조로 행동을 표현한다. 게임 NPC AI에서 처음 활발히 쓰였다. 노드를 추가해도 구조가 크게 복잡해지지 않아, 예외 상황이 많은 로봇 행동 관리에 적합하다.

- **트리 용어**: Root, Branch, Leaf, Parent/Child, Sibling, **Blackboard**(노드 객체끼리 공유하는 메모리 칠판)
- **반환값**: 모든 노드는 `SUCCESS`, `FAILURE`, `RUNNING` 중 하나를 반환한다. 자식의 결과가 부모로 **버블업**되며, **틱(Tick)** 단위로 실행된다.
- **실행 노드 (Leaf)**: Action(문 열기 등), Condition(문이 열려 있는가 등)
- **제어 노드**:
  - **Decorator**: 자식 하나의 결과를 꾸밈 — Inverter(결과 반전), Repeat(n회 반복), Retry, ForceSuccess/ForceFailure, Timeout 등
  - **Composite**: 여러 자식을 묶음

| Composite | 동작 | RUNNING 처리 |
|---|---|---|
| **Selector (?)** = ROS2 `Fallback` | 왼쪽부터 실행해 **하나라도 성공하면** 멈추고 성공 (OR) | RUNNING인 자식의 인덱스를 기억했다가, 다음 틱에 그 자식부터 재개 |
| **Sequence (→)** | 왼쪽부터 실행해 **하나라도 실패하면** 멈추고 실패 (AND) | 위와 같음 |
| **Parallel** | 모든 자식을 순서 없이 동시에 실행하고, 성공한 수가 임계값 이상이면 성공 | 메모리 없이 매번 전체 평가 |
| `ReactiveFallback` / `ReactiveSequence` | Fallback·Sequence와 같지만, RUNNING이어도 **매 틱 왼쪽부터 다시 검사** | 배터리 체크처럼 매 틱 확인해야 하는 조건에 사용. 앞쪽 조건이 RUNNING이 되면 뒤쪽 작업은 중단됨 |
| `PipelineSequence` | 앞 단계가 다시 RUNNING이 되어도, 이미 진행 중인 뒤 단계는 **끝까지 밀고 감** | 카메라 입력 → AI 검출 → 행동처럼 파이프라인을 끊으면 안 될 때 |
| `RecoveryNode` | 자식 2개: 왼쪽 = 메인 행동, 오른쪽 = 회복 행동. 메인이 실패하면 회복 후 메인 재시도 | 재시도 횟수를 초과하거나 회복 자체가 실패하면 최종 실패 |
| `RoundRobin` | 결과와 상관없이 다음 틱에는 **다음 자식**을 실행해서 모든 자식에 기회를 줌 | — |

Nav2의 `bt_navigator`가 이 BT로 전체를 총괄한다. 실습에서 로봇이 길을 잃었을 때 후진(BackUp)하고 회전(Spin)한 것이 `RecoveryNode`의 회복 행동이다.

---

## 3. 핵심 기술

### 3.1 문제 진단: 목표를 찍어도 로봇이 움직이지 않음

1. `ros2 lifecycle get /bt_navigator` 등으로 4개 서버가 모두 `active`인지 확인했다. `active`가 아니면 bringup에 **`autostart:=true`**를 추가한다.
2. 로그를 읽었다. `bt_navigator`는 목표를 받았고, `planner_server`는 경로를 계산해 Controller에 계속 넘겼다. 그런데 `controller_server`가 계속 실패했고, `behavior_server`의 Spin도 시간 초과로 실패했다. → **속도 명령 쪽 문제**로 범위를 좁혔다.
3. `ros2 topic info /cmd_vel -v`로 확인한 결과:

   | 노드 | 역할 | 메시지 타입 |
   |---|---|---|
   | Nav2 (`collision_monitor`, `docking_server` 등) | Publisher | `geometry_msgs/msg/Twist` |
   | `ros_gz_bridge` (Gazebo) | Subscriber | `geometry_msgs/msg/TwistStamped` |

4. **메시지 타입이 다르면 노드끼리 대화할 수 없다**(Day 1 Pub/Sub에서 배운 원칙). 브리지 설정에서 구독 타입을 `Twist`로 바꿔 해결했다.

### 3.2 `9_navigation` 패키지

`8_custom_config`에서 Gazebo를 띄우는 두 launch 파일(세트)과 모델 폴더를 가져오고, 브리지 설정도 패키지 안으로 옮겼다.

| 파일 | 원본 | 수정 내용 |
|---|---|---|
| `launch/my_nav_world.launch.py` | `8_custom_config/my_world_edit.launch.py` | `launch_file_dir2`를 `9_navigation/launch`로 변경, 스폰 파일을 `spawn_my_burger_edit`로 변경 |
| `launch/spawn_my_burger_edit.launch.py` | `8_custom_config/spawn_my_burger.launch.py` | 29번째 줄의 `model.sdf` 경로를 `9_navigation`으로, 62번째 줄의 브리지 경로를 `turtlebot3_gazebo/params`에서 **`9_navigation/config`**로 변경 |
| `config/turtlebot3_burger_bridge.yaml` | `/opt/ros/jazzy/share/turtlebot3_gazebo/params/` | `cmd_vel`의 `ros_type_name`을 `TwistStamped`에서 **`Twist`**로 변경 |
| `models/turtlebot3_burger/*` | `8_custom_config/models/turtlebot3_burger/` | 수정 없음 |

```yaml
# gz topic subscribed to by DiffDrive plugin
- ros_topic_name: "cmd_vel"
  gz_topic_name: "cmd_vel"
  ros_type_name: "geometry_msgs/msg/Twist"   # TwistStamped -> Twist
  gz_type_name: "gz.msgs.Twist"
  direction: ROS_TO_GZ
```

월드 파일은 `6_gazebo/worlds/custom.world`를 그대로 쓴다.

### 3.3 `10_costmap` 패키지

설정 파일(yaml)을 바꾸려면, 그 파일을 **바라보는 줄이 있는 launch 파일**도 함께 가져와야 한다. 그래서 둘을 세트로 복사했다.

| 파일 | 원본 | 수정 내용 |
|---|---|---|
| `launch/nav_bringup_costmap.launch.py` | `/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py` | `bringup_dir2 = get_package_share_directory('10_costmap')`를 **추가**. `params_file` 기본값만 `bringup_dir2/config/nav2_params.yaml`로 변경 (폴더명도 `params`에서 `config`로) |
| `config/nav2_params.yaml` | `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` | Costmap 파라미터 튜닝 |

`launch_dir`는 그대로 `nav2_bringup/launch`를 써야 한다. `localization_launch.py`와 `navigation_launch.py`를 거기서 include하기 때문이다. 처음에 지도가 안 뜬 원인을 찾을 때 이 부분을 확인했다.

**`nav2_params.yaml`의 주요 항목**

| 위치 | 파라미터 | 값 | 의미 |
|---|---|---|---|
| `global_costmap` | `robot_radius` | 0.5 (실험값) | 기본값 0.22. 실제 TurtleBot3 Burger 반지름은 **0.105m** |
| `global_costmap.inflation_layer` | `inflation_radius` / `cost_scaling_factor` | 0.7 / 3.0 | 팽창 영역의 반경과 비용 감소 기울기 |
| `local_costmap` | `rolling_window`, `width`, `height` | true, 3, 3 | 로봇을 따라다니는 3m × 3m 창 |
| `local_costmap` | `robot_radius` / `inflation_radius` | 0.22 / 0.70 | Global과 다르게 설정 가능 |
| `planner_server` | `use_astar` | false | Dijkstra 사용 |
| `controller_server.FollowPath` | `plugin` | `MPPIController` | `batch_size` 2000, `time_steps` 56, `model_dt` 0.05 |

**실행 중 파라미터 변경**: 노드를 다시 띄우지 않고 바로 반영할 수 있다. 이름은 yaml의 들여쓰기 계층을 `.`으로 이어 쓴다.

```bash
ros2 param set /global_costmap/global_costmap robot_radius 0.105
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.4
```

`robot_radius`, `inflation_radius`는 즉시 반영된다. 반면 MPPI의 `batch_size`처럼 다시 빌드하고 실행해야 반영되는 파라미터도 있다.

### 3.4 Dijkstra / A* 구현 (`dijkstra_astar.py`)

수업가이드 39번의 템플릿을 완성했다. 두 알고리즘 모두 `heapq`로 Open Set을 관리하고, `closed_set`으로 탐색이 끝난 노드를 거르며, `came_from`으로 경로를 역추적한다.

```python
# 공통: 주변 노드 갱신
neighbor = current[0] + i, current[1] + j
g_score_tmp = g_score[current] + 1
if g_score_tmp < g_score.get(neighbor, float("inf")):
    came_from[neighbor] = current
    g_score[neighbor] = g_score_tmp
    # Dijkstra: f(n) = g(n)
    heapq.heappush(oheap, (g_score_tmp, neighbor))
    # A*:       f(n) = g(n) + h(n)  (h = 맨해튼 거리)
    # f_score[neighbor] = g_score_tmp + heuristic(neighbor, goal)
    # heapq.heappush(oheap, (f_score[neighbor], neighbor))
```

---

## 4. 실험 과정

1. **Nav2 실행**: Gazebo(turtlebot3_world)와 RViz를 실행했다. RViz 디스플레이 설정은 다음과 같다.
   - Map: `/map`, Durability **Transient Local**
   - ParticleCloud: Reliability **Best Effort**
   - PoseWithCovariance: `/amcl_pose`
   - Pose: `/goal_pose`

   그다음 `nav2_bringup`을 실행하고, **2D Pose Estimate(P)**로 초기 포즈를 찍은 뒤 **2D Goal Pose(G)**로 목표를 찍었다.
2. **진단**: 로봇이 움직이지 않아 lifecycle 상태, 로그, `cmd_vel` 타입을 차례로 확인했다(3.1).
3. **`9_navigation` 생성**: 패키지를 만들고, 브리지 타입을 `Twist`로 바꾼 뒤 `glob`으로 `setup.py`를 작성했다. 커스텀 월드에서 `custom_world.yaml` 지도로 자율주행에 성공했다.
4. **회복 행동 관찰**: 초기 포즈를 일부러 엉뚱하게 찍어 보았다. `behavior_server`가 Spin(1.57rad)과 BackUp을 반복하며 위치를 다시 찾으려 했다.
5. **Global Costmap 확인**: RViz에 `/global_costmap` 아래의 costmap, obstacle_layer, static_layer, published_footprint(Polygon)를 추가했다. Color Scheme은 `costmap`, Alpha는 낮게 두고, 설정을 `globalcostmap.rviz`로 저장했다.
6. **장애물 추가**: Gazebo에서 원기둥을 추가하자 Obstacle Layer에는 나타났지만 Static Layer에는 나타나지 않았다.
7. **`10_costmap` 생성**: `robot_radius`를 0.5로 키워 빌드해 보고, `ros2 param set`으로 `robot_radius`(0.01, 0.1, 0.3, 0.105)와 `inflation_radius`(0.1, 0.4, 1.5)를 바꿔 가며 관찰했다.
8. **Local Costmap 확인**: `/local_costmap` 아래의 costmap, voxel_marked_cloud, footprint, PointCloud2를 추가해 Global Costmap과 겹쳐 보고, `localcostmap.rviz`로 저장했다.
9. **Dijkstra와 A* 비교**: 같은 격자 지도에서 두 알고리즘을 실행해 비교했다.

---

## 5. 결과 및 분석

### 결과

**Costmap 파라미터 변화**

| 변경 | 관찰 결과 |
|---|---|
| `robot_radius` 0.5 | 하늘색 내접 장애물 영역이 크게 넓어져, 좁은 통로의 빈 공간이 사라짐 |
| `robot_radius` 0.1 → 0.3 | 내접 영역(하늘색)이 점점 두꺼워짐 |
| `inflation_radius` 0.1 → 0.4 | 팽창 그라데이션이 벽 주변에만 얇게 생김 |
| `inflation_radius` 1.5 | 지도 전체가 고비용이 되어, 안전한 경로를 고르는 의미가 줄어듦 |

**Dijkstra와 A* 비교** (8 × 10 격자, S=(0,0), G=(5,4), 4방향 이동)

| | Dijkstra | A* (맨해튼) |
|---|---|---|
| 경로 길이 | 13칸 | 13칸 |
| 탐색한 노드 수 | **45개** | **32개** |
| 실행 시간 | 약 0.074ms | 약 0.059ms |

```
 S  .  .  .  .  .  .  .  .  .
 *  #  #  #  #  #  #  #  .  .
 *  *  .  .  .  .  .  #  .  .
 .  *  #  #  #  #  .  #  .  .
 .  *  #  .  .  #  .  #  .  .
 .  *  #  .  G  #  .  .  .  .
 .  *  #  #  *  #  #  #  #  .
 .  *  *  *  *  .  .  .  .  .
```

두 알고리즘 모두 같은 최단 경로(13칸)를 찾았다. A*는 휴리스틱 덕분에 목표 방향 위주로 탐색해서, 탐색 노드를 약 29% 줄였다. 맨해튼 거리는 4방향 격자에서 실제 거리를 넘지 않는(admissible) 휴리스틱이어서, 이 경우 A*도 최적 경로를 보장한다. 실행 시간은 지도가 작아 차이가 미미하고 측정할 때마다 달라진다. 실제 지도처럼 칸이 많아질수록 탐색 노드 수 차이가 커진다.

### 잘 안 된 점과 원인
- **목표를 찍어도 로봇이 움직이지 않음**: Nav2는 `Twist`를 보내는데 Gazebo 브리지는 `TwistStamped`를 구독하고 있었다. 브리지 yaml에서 타입을 맞춰 해결했다.
- **RViz에 지도가 안 보임**: `/map`은 map_server가 **한 번만** 발행한다. 그래서 Durability를 `Transient Local`로 해야 나중에 켠 RViz도 지도를 받는다.
- **엉뚱한 초기 포즈**: `behavior_server`가 회복 행동을 반복했지만, 초기 포즈가 너무 틀리면 결국 실패했다. Localization에는 초기 포즈가 매우 중요하다.
- **RViz에서 Global Costmap 해상도 변경이 안 보임**: 내부적으로는 반영되지만 렌더링에는 나타나지 않는다(알려진 버그).

### 보완할 점
- `robot_radius`를 실제 크기(0.105m)와 똑같이 두는 것이 항상 좋지는 않다. 딱 맞추면 아슬아슬한 주행이 된다. Global은 실제보다 조금 크게(보수적으로), Local은 실제 크기에 가깝게(민첩하게) 두는 조합을 시험해 볼 수 있다.
- `inflation_radius`는 `robot_radius`와의 비율, 그리고 통로 폭을 고려해 정해야 한다.
- MPPI Critic의 `cost_weight`·`cost_power`를 바꿔 보며, 어떤 Critic 조합이 어떤 주행 행동을 만드는지 정리할 것(최종 프로젝트 발표 내용).
- Project #2: Groot2로 Nav2 Behavior Tree(`navigate_to_pose_w_replanning_and_recovery.xml`)를 해석하고, 회복 행동을 보강해 Localization 성공률을 높인다.

---

## 6. 파일 구조

```
261206/
├── 9_navigation/
│   ├── launch/
│   │   ├── my_nav_world.launch.py          # 커스텀 월드 + 로봇 스폰
│   │   └── spawn_my_burger_edit.launch.py  # 모델·브리지를 내 패키지에서 읽음
│   ├── config/turtlebot3_burger_bridge.yaml  # cmd_vel: Twist
│   ├── models/turtlebot3_burger/             # model.sdf, model.config, model-1_4.sdf
│   └── setup.py                              # glob으로 launch, config, models 등록
├── 10_costmap/
│   ├── launch/nav_bringup_costmap.launch.py  # nav2 bringup (params만 내 패키지)
│   ├── config/nav2_params.yaml               # Costmap, Planner, MPPI 설정
│   └── setup.py
├── globalcostmap.rviz     # RViz 설정 (Global Costmap)
├── localcostmap.rviz      # RViz 설정 (Local Costmap)
└── dijkstra_astar.py      # Dijkstra / A* 비교 실습
```

- `9_navigation`은 `6_gazebo`(월드 파일)에 의존한다.
- 지도는 `261205/map/custom_world.yaml`을 쓴다.

---

## 7. 실행 방법

### 의존성
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-turtlebot3-gazebo
export TURTLEBOT3_MODEL=burger
```

### 빌드
```bash
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 6_gazebo 9_navigation 10_costmap
source install/setup.bash
```

### 자율주행 (터미널 3개)
```bash
# 1. 커스텀 월드 + 로봇
ros2 launch 9_navigation my_nav_world.launch.py

# 2. RViz (저장한 설정)
rviz2 -d ~/.rviz2/globalcostmap.rviz

# 3. Nav2 bringup (내 nav2_params.yaml 사용)
ros2 launch 10_costmap nav_bringup_costmap.launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
    use_sim_time:=true autostart:=true
```

RViz에서 **P**(2D Pose Estimate)로 초기 포즈를 찍고, **G**(2D Goal Pose)로 목표를 찍는다.

### 상태 확인 및 디버깅
```bash
ros2 lifecycle get /bt_navigator
ros2 lifecycle get /planner_server
ros2 lifecycle get /controller_server
ros2 lifecycle get /behavior_server
ros2 topic info /cmd_vel -v            # Publisher, Subscriber 메시지 타입 비교
```

### 파라미터 실시간 변경
```bash
ros2 param set /global_costmap/global_costmap robot_radius 0.105
ros2 param set /global_costmap/global_costmap inflation_layer.inflation_radius 0.4
```

### Dijkstra / A*
```bash
python3 dijkstra_astar.py
```

### 참조한 시스템 파일 (복사만 했고, `/opt` 원본은 수정하지 않음)

| 원본 경로 | 복사 위치 |
|---|---|
| `/opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml` | `9_navigation/config/` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/turtlebot3_world.launch.py` (8번에서 이름 변경) | `9_navigation/launch/my_nav_world.launch.py` |
| `/opt/ros/jazzy/share/turtlebot3_gazebo/launch/spawn_turtlebot3.launch.py` (8번에서 이름 변경) | `9_navigation/launch/spawn_my_burger_edit.launch.py` |
| `/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py` | `10_costmap/launch/nav_bringup_costmap.launch.py` |
| `/opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml` | `10_costmap/config/nav2_params.yaml` |

```bash
# 예: 시스템 파일을 내 패키지로 복사
cp /opt/ros/jazzy/share/turtlebot3_gazebo/params/turtlebot3_burger_bridge.yaml \
   ~/robot_navigation/colcon_ws/src/9_navigation/config/
cp /opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py \
   ~/robot_navigation/colcon_ws/src/10_costmap/launch/nav_bringup_costmap.launch.py
cp /opt/ros/jazzy/share/nav2_bringup/params/nav2_params.yaml \
   ~/robot_navigation/colcon_ws/src/10_costmap/config/
```
