# Project02 — Behavior Tree 기반 자율주행 복구(Recovery) 행동 설계

## 1. 개요

Nav2의 기본 Behavior Tree(`navigate_to_pose_w_replanning_and_recovery.xml`)를 `nav_to.xml`로 복사해 수정했다. 목표는 **위치 추정(Localization)이 틀려서 경로를 못 찾는 상황**을 BT의 복구 행동으로 스스로 해결하는 것이다. 수업에서 2D Pose Estimate를 대충 찍으면 로봇이 출발하지 못하고 주행이 끝나 버리는 일이 많았는데, 이것을 사람이 다시 찍어 주지 않아도 복구되게 만드는 것이 목표다.

| 패키지 | 내용 |
|---|---|
| `11_bt` | `10_costmap`의 bringup launch·`nav2_params.yaml`을 가져오고, `bt_navigator`가 내가 수정한 BT 파일(`edit/nav_to.xml`)을 읽도록 설정 |

원본 BT 파일은 `/opt`에서 `original/`로 복사만 하고 수정하지 않았다(비교·복구용). 수정은 `edit/` 폴더의 `nav_to.xml`에서만 했다.

---

## 2. 이론적 배경

### 2.1 Behavior Tree 핵심 노드

| 노드 | 동작 |
|---|---|
| `Sequence` | 왼쪽부터 실행, 하나라도 실패하면 실패 (AND) |
| `Fallback` | 왼쪽부터 실행, 하나라도 성공하면 성공 (OR) |
| `ReactiveFallback` | Fallback과 같지만 RUNNING 중에도 매 틱 왼쪽 조건부터 다시 검사 |
| `PipelineSequence` | 앞 단계가 다시 RUNNING이 되어도 이미 실행 중인 뒤 단계를 계속 진행 |
| `RecoveryNode` | 자식 2개. 왼쪽(메인)이 실패하면 오른쪽(복구)을 실행하고 메인을 재시도. 재시도 횟수를 넘기거나 복구가 실패하면 최종 실패 |
| `RoundRobin` | 호출될 때마다 **다음 자식**을 실행. 자식이 실패하면 같은 틱에 그다음 자식을 시도하고, 전부 실패하면 실패 |
| `RateController` | 자식을 정해진 주기(Hz)로만 실행 |

### 2.2 Nav2 에러 코드

Nav2의 Planner·Controller·Behavior는 실패할 때 원인을 에러 코드로 Blackboard에 남긴다(`error_code_id`). BT는 이 코드를 보고 어떤 복구를 할지 정할 수 있다.

| 서버 | 코드 | 의미 |
|---|---|---|
| Planner (`ComputePathToPose`) | 207 `TIMEOUT`, 208 `NO_VALID_PATH` | 시간 초과, 경로 없음 |
| Controller (`FollowPath`) | 103 `INVALID_PATH` | 받은 경로가 유효하지 않음 |
| | 104 `PATIENCE_EXCEEDED` | 유효한 제어를 못 낸 상태가 `failure_tolerance`(0.3초)를 넘음 |
| | 105 `FAILED_TO_MAKE_PROGRESS` | 10초 동안 0.5m도 못 움직임 (progress checker) |
| Behavior (`Spin`) | 0 `NONE`, 701 `TIMEOUT`, 703 `COLLISION_AHEAD` | 성공, 시간 초과, 충돌 예상 |

- `WouldAPlannerRecoveryHelp`는 {UNKNOWN, NO_VALID_PATH, TIMEOUT}, `WouldAControllerRecoveryHelp`는 {UNKNOWN, PATIENCE_EXCEEDED, FAILED_TO_MAKE_PROGRESS, NO_VALID_CONTROL}일 때 SUCCESS를 반환한다.
- 이번 설정의 Planner(NavFn)는 시작점이 장애물 안이면 로봇 칸만 비우고 계획하므로 `START_OCCUPIED`(205)를 내지 않는다. 길이 없으면 `tolerance`(0.5m) 안에서도 못 찾았다는 뜻으로 208을 낸다.

### 2.3 AMCL과 위치 추정 실패

AMCL은 파티클 필터로 지도 위 로봇 위치를 추정한다. 2D Pose Estimate를 찍으면 그 주변에만 파티클이 뿌려진다.
- **조금 틀린 경우**: 실제 위치가 파티클 분포 안에 있다. 로봇이 회전해 새 스캔이 들어오면 맞는 파티클의 가중치가 커져 보정된다. AMCL은 `update_min_a`(0.2rad)만큼 돌 때마다 갱신하므로 제자리 360도 회전이면 약 30번 갱신된다.
- **크게 틀린 경우** (예: 방향 180도 오류): 실제 자세 근처에 파티클이 없어 회전만으로는 못 고친다. 내 설정은 `recovery_alpha_slow/fast = 0.0`이라 AMCL이 스스로 랜덤 파티클을 추가하지도 않는다. 이때는 AMCL의 `reinitialize_global_localization` 서비스로 **파티클을 맵 전체에 다시 퍼뜨린 뒤** 회전하며 수렴시켜야 한다.
- **위치가 틀리면 경로 계획이 실패한다**: Costmap의 Obstacle Layer는 라이다 스캔을 *추정 자세* 기준으로 지도에 찍는다. 방향이 180도 틀리면 뒤쪽 벽이 앞쪽 빈 공간에 찍혀 로봇 주위에 가짜 벽이 생기고, Planner가 208(경로 없음)을 낸다. 실험(6장)에서 확인했다.

### 2.4 원본 BT 분석과 한계

원본 BT의 메인 주행은 1Hz로 경로를 다시 계획하고(`RateController` + `ComputePathToPose`), 그 경로를 MPPI로 따라간다(`FollowPath`). 각 단계가 실패하면 먼저 해당 Costmap만 초기화해 본다. 그래도 실패하면 오른쪽 복구 파트가 `RoundRobin`으로 [Costmap 초기화 → Spin 1.57rad → Wait 5초 → BackUp 0.3m]를 하나씩 시도한다. 재시도는 6번이다.

위치 추정 실패에 대해서는 한계가 있다.
1. **전역 재위치 추정이 없다**: 초기 방향이 크게 틀리면 90도 회전으로는 AMCL이 맞는 자세로 넘어가지 못한다. 실험에서 6번 모두 실패했다(6장).
2. **Costmap 초기화가 소용없다**: 초기화하자마자 같은 틀린 자세로 스캔이 다시 찍혀 가짜 벽이 곧바로 다시 생긴다.
3. **복구 순서가 실패 원인과 무관하다**: 6번의 재시도를 위치 보정에 도움이 안 되는 대기·후진에도 똑같이 쓴다.

---

## 3. 설계

### 3.1 수정한 Behavior Tree

![Project02 BT](./bt_screenshot.png)

> Groot2에서 `nav2_tree_nodes.xml`을 먼저 열고 `edit/nav_to.xml`을 연 화면

```
NavigateRecovery (RecoveryNode, 6회)
├── NavigateWithReplanning (PipelineSequence)            ← 원본과 동일
│   ├── ControllerSelector / PlannerSelector
│   ├── RateController 1Hz → RecoveryNode(ComputePathToPose | 실패 시 Global Costmap 초기화)
│   └── RecoveryNode(FollowPath | 실패 시 Local Costmap 초기화)
└── RecoverySequence (Sequence)
    ├── IsRecoverable (Fallback)                          ← 원본과 동일
    │   ├── WouldAControllerRecoveryHelp
    │   └── WouldAPlannerRecoveryHelp
    └── RecoveryFallback (ReactiveFallback)
        ├── GoalUpdated                                   ← 새 목표가 오면 복구 중단
        └── EscalatingRecovery (RoundRobin)               ← 수정: 약한 복구 → 강한 복구
            ├── LocalRelocalization (Sequence)
            │   ├── Spin360: Spin 6.28rad (20초)
            │   └── Clear Local / Global Costmap
            ├── WaitAndReplan (Sequence)
            │   ├── Wait 3초
            │   └── Clear Global Costmap
            └── GlobalRelocalization (Sequence)
                ├── IsFreeToRotate: AreErrorCodesPresent(spin_error_code ∈ {0})
                ├── ReinitializeGlobalLocalization
                ├── GlobalSpin1, GlobalSpin2: Spin 6.28rad × 2
                └── Clear Global / Local Costmap
```

### 3.2 BT 해석 (실패가 반복될 때의 흐름)

| 복구 순서 | 실행되는 노드 | 하는 일 |
|---|---|---|
| 1, 4회차 | `LocalRelocalization` | 제자리 360도 회전으로 AMCL이 모든 방향의 벽과 맞춰 보게 한다. 회전이 끝난 뒤 Costmap을 비워, 틀린 자세로 찍힌 가짜 장애물을 지운다 |
| 2, 5회차 | `WaitAndReplan` | 3초 기다린 뒤 Global Costmap을 비우고 다시 계획한다. 사람처럼 지나가는 장애물이 원인이면 여기서 풀린다 |
| 3, 6회차 | `GlobalRelocalization` | 직전 회전이 성공했을 때만(`IsFreeToRotate`) 파티클을 맵 전체에 다시 퍼뜨리고 2바퀴 돌며 처음부터 위치를 찾는다 |

- 각 복구가 끝나면 `RecoveryNode`가 메인 주행을 다시 시도한다. 그래서 복구 하나로 문제가 풀리면 바로 재계획 → 주행이 재개된다.
- `RoundRobin`은 다음 복구 때 다음 자식을 실행하므로 실패가 반복될수록 강한 복구로 올라간다. `IsFreeToRotate`가 실패하면 `GlobalRelocalization` 전체가 실패하고, `RoundRobin`이 같은 틱에 다음 자식(`LocalRelocalization`)을 실행한다.
- `GoalUpdated`가 `ReactiveFallback`의 맨 앞에 있어서, 복구 중에 새 목표가 들어오면 매 틱 바로 감지해 복구를 멈추고 새 목표로 주행한다(원본과 같음).

### 3.3 설계 근거

1. **비용이 작은 복구부터 한다.** 회전과 Costmap 초기화는 현재 위치 추정을 버리지 않는다. 전역 재위치 추정은 기존 추정을 통째로 버리는 강한 조치라서 마지막 단계에 둔다.
2. **회전을 360도로 키우고, Costmap 초기화는 회전 뒤에 한다.** 원본의 90도 회전은 주변 벽을 일부만 보여준다. 처음에는 초기화를 회전 앞에 두었는데, 그러면 회전하는 동안 틀린 자세로 가짜 벽이 다시 찍힌다. 회전으로 자세가 보정된 뒤에 지워야 효과가 있다. 회전 시간은 최대 1.0rad/s에서 한 바퀴 약 7초라서 `time_allowance`를 10초에서 20초로 늘렸다.
3. **전역 재위치 추정을 에러 코드로 거르지 않는다.** 처음에는 경로 추종 실패(104/105/106)일 때만 실행하도록 막아 두었다. 실험해 보니 위치가 틀린 경우는 가짜 벽 때문에 **경로 계획 실패(208)** 로 나타났고, 이 조건 때문에 전역 재위치 추정이 한 번도 실행되지 않아 실패했다(6.2절). 그래서 이 조건을 뺐다.
4. **대신 `IsFreeToRotate`로 거른다.** 로봇이 장애물에 끼어 회전도 못 하는데 파티클을 맵 전체에 퍼뜨리면, 움직임 없이 스캔 한 장으로 수렴하다가 엉뚱한 곳으로 가 버린다. 실험에서 실제로 위치를 1.5m 넘게 잃었다(6.2절). 그래서 직전 `Spin`이 성공했을 때(`spin_error_code == 0`)만 실행한다. 회전할 수 있어야 재배치한 파티클을 수렴시킬 수 있기 때문이다.
5. **원본의 BackUp은 뺐다.** Jazzy의 `BackUp`은 충돌 검사를 끌 수 없어서, 장애물에 붙어 있으면 시작하자마자 실패한다(원본 C1 결과). 넓은 곳에서는 후진해도 위치 추정 문제를 풀지 못한다. 그 재시도 기회를 위치 보정에 쓰는 편이 낫다고 판단했다.

---

## 4. 파일 세부 설명

### 4.1 `behavior_trees/edit/nav_to.xml`
3장의 BT. 메인 주행 파트는 원본과 같고 복구 파트(`RecoverySequence`)를 다시 설계했다. 모든 노드는 Nav2 기본 플러그인(`nav2_tree_nodes.xml`)이라 별도 C++ 플러그인 빌드가 필요 없다. `Spin` 두 종류(`Spin360`, `GlobalSpin1/2`)가 같은 Blackboard 키 `{spin_error_code}`에 결과를 쓰고, `IsFreeToRotate`가 그 값을 읽는다.

### 4.2 `config/nav2_params.yaml`
`10_costmap/config/nav2_params.yaml`을 복사한 뒤 아래만 바꿨다.

| 위치 | 변경 | 이유 |
|---|---|---|
| `bt_navigator.default_nav_to_pose_bt_xml` | 추가: `/home/edu46/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml` | 기본 BT 대신 내 BT 사용 (수업가이드 42번) |
| `bt_navigator.default_nav_through_poses_bt_xml` | 추가: `.../edit/nav_thru.xml` | 같은 방식으로 경유점 주행 BT 지정 (수정 안 함) |
| `amcl.max_particles` | 2000 → 5000 | 전역 재위치 추정 때 맵 전체에 퍼뜨릴 파티클을 충분히 확보. 수렴하면 KLD 샘플링으로 `min_particles`(500)까지 줄어든다 |
| `global_costmap.robot_radius` | 0.5 → 0.22 | 0.5는 10_costmap에서 Costmap 변화를 보려던 실험값. 이대로 두면 좁은 통로가 팽창 영역으로 막혀 경로 계획이 자주 실패해서 기본값으로 되돌림 |

YAML은 `$HOME` 같은 환경변수를 풀어 주지 않아서 BT 경로는 절대경로로 적었다. 다른 PC에서 실행하면 `edu46` 부분을 본인 사용자 이름으로 바꿔야 한다.

### 4.3 `launch/nav_bringup_bt.launch.py`
`/opt/ros/jazzy/share/nav2_bringup/launch/bringup_launch.py`를 복사한 `10_costmap`의 launch 파일에서 아래 한 줄만 바꿨다.
```python
bringup_dir2 = get_package_share_directory('11_bt')
```
`params_file`의 기본값이 `os.path.join(bringup_dir2, 'config', 'nav2_params.yaml')`이다. 그래서 따로 인자를 주지 않아도 이 패키지의 `nav2_params.yaml`이 쓰인다. 나머지(`localization_launch.py`로 map_server·AMCL 실행, `navigation_launch.py`로 planner·controller·behavior·bt_navigator 실행)는 nav2_bringup의 launch를 그대로 include한다.

### 4.4 `setup.py`, `package.xml`
`setup.py`는 `glob`으로 `launch/*.launch.py`와 `config/*.yaml`을 `share/11_bt/`에 설치한다. 그래야 `get_package_share_directory('11_bt')`로 launch와 params를 찾을 수 있다. BT XML은 `nav2_params.yaml`에서 `src` 경로를 직접 가리키므로, 빌드 없이 Groot2에서 수정·저장한 내용이 다음 실행에 바로 반영된다.

---

## 5. 실험 과정

### 5.1 준비
1. `11_bt` 패키지를 만들고 `behavior_trees/original`, `behavior_trees/edit` 폴더를 생성했다.
2. `/opt`에서 `nav2_tree_nodes.xml`, `navigate_to_pose_w_replanning_and_recovery.xml`, `navigate_through_poses_w_replanning_and_recovery.xml`을 `original/`로 복사하고, `edit/`에 다시 복사해 `nav_to.xml`, `nav_thru.xml`로 이름을 바꿨다.
3. `10_costmap`의 `nav2_params.yaml`과 launch 파일을 가져와 BT 경로 2줄을 추가했다.
4. `nav_to.xml`의 복구 파트를 수정하고, 실험 결과를 보며 두 번 고쳤다(6.2절). 최종본을 Groot2로 열어 구조를 확인했다(3.1절 스크린샷).

### 5.2 환경과 측정 방법
- Ubuntu 24.04 + ROS 2 Jazzy, Gazebo Harmonic. `custom.world`에 burger를 (-2.0, -0.5)에 스폰하고 `custom_world.yaml` 지도를 쓴다.
- 같은 조건을 여러 번 반복하려고 시뮬레이션을 매번 새로 띄우고 같은 명령을 보냈다.
  - 초기 위치: `/initialpose` 토픽에 RViz 2D Pose Estimate와 같은 메시지(같은 공분산)를 보낸다.
  - 목표: `navigate_to_pose` 액션. 액션 목표의 `behavior_tree` 필드에 `original/` 파일 경로를 넣으면 원본 BT로, 비우면 `nav2_params.yaml`의 내 BT로 주행한다. 그래서 다른 조건은 모두 같고 BT만 다르다.
  - 장애물: `ros2 run ros_gz_sim create`로 상자를 Gazebo에 추가한다.
- 기록: `/behavior_tree_log`로 어떤 복구 노드가 실행됐는지, 액션 결과로 성공 여부와 에러 코드를 남겼다. 지도 프레임이 Gazebo 월드 좌표와 같은 것을 확인한 뒤, 실제 위치(Gazebo `/odom` + 스폰 위치)와 AMCL 추정(`/amcl_pose`)을 비교했다.

### 5.3 시나리오

| 시나리오 | 재현 방법 | 목표 |
|---|---|---|
| 0. 기준 | 초기 위치를 실제와 같게 (-2.0, -0.5, 0°) | (1.2, 0.6) |
| A. 초기 방향 오류 | 위치는 맞고 **방향을 180도 틀리게** (-2.0, -0.5, 180°) | (1.2, 0.6) |
| C1. 장애물 끼임 | 출발 약 3초 뒤 로봇 정면 0.45m에 상자 생성 → 생성이 1~2초 늦어 로봇과 겹쳐 끼임 | (1.2, 0.6) |
| C2. 출구 완전 차단 | 출발 약 2초 뒤 로봇 정면 1.0m에 상자 생성 → 출발 구역의 출구가 모두 막힘 | (1.2, 0.6) |

---

## 6. 결과 및 분석

시연 영상: [`demo.mp4`](./demo.mp4) (82초) — 시나리오 A를 원본 BT, 수정한 BT 순서로 녹화했다. RViz 화면이고, 오른쪽에 BT 노드 실행 기록과 AMCL 위치 오차(실제 위치와의 거리)를 표시했다. 수정한 BT는 3번 녹화해 성공한 회차를 넣었다(앞의 2번은 6.3절의 이유로 실패).

시간은 초기 위치를 보낸 때부터 잰 값이다(목표는 그 약 4초 뒤에 보냈다).

### 6.1 원본 BT vs 수정한 BT

| 시나리오 | 원본 BT | 수정한 BT (최종) |
|---|---|---|
| 0. 기준 | 성공(17.1초, 복구 0회, 목표와 0.21m) | 성공(16.5초, 복구 0회, 목표와 0.18m). 정상 주행은 원본과 같음 |
| A. 초기 방향 오류 | **0/6 성공**. 모두 208로 중단(22~34초, 평균 26.4초). 90도 회전 뒤에도 AMCL 방향이 거의 반대로 남음 | **5/8 성공**. 성공한 경우 47~49초(평균 47.9초), 목표와 실제 거리 0.13~0.21m. `GlobalRelocalization` 뒤 경로가 생김. 실패 3번은 61~62초에 208로 중단 |
| C1. 장애물 끼임 | 실패(44초, 103). `BackUp`이 충돌 검사로 0.02초 만에 실패 | 실패(152초, 208). `IsFreeToRotate`가 매번 막아 전역 재위치 추정을 안 함 → 위치 추정 유지 (오차 0.2m) |
| C2. 출구 완전 차단 | 실패(27초, 208) | 실패(71초, 208). 전역 재위치 추정이 엉뚱한 곳으로 수렴해 위치를 잃음 (오차 1.6m) |

### 6.2 실험하면서 고친 점

| 버전 | 문제 | 수정 |
|---|---|---|
| 1차 | A에서 전역 재위치 추정이 실행되지 않고 실패. 위치 오류가 104/105/106이 아니라 208로 나타나서 `IsFollowFailure` 조건에 걸림 | 에러 코드 조건 삭제. Costmap 초기화를 회전 뒤로 이동 |
| 2차 | A는 성공. 하지만 C1에서 회전을 못 하는데도 전역 재위치 추정을 해서, 추정 위치가 (-0.05, -0.15)로 튐 (실제 (-1.39, -1.02)) | `IsFreeToRotate` 추가. 한 번도 발동하지 않은 104/106 후진 분기는 삭제 |
| 최종 | C1에서 전역 재위치 추정을 건너뛰고 위치를 유지함 | — |

### 6.3 잘 안 된 점과 원인
- **전역 재위치 추정이 항상 맞는 곳으로 수렴하지는 않는다** (A에서 5/8). 성공한 5번은 모두 첫 회전 뒤 경로가 잠깐 생겨 로봇이 (-1.55, -1.15) 근처로 움직인 다음 전역 재위치 추정을 했다. 실패한 3번은 모두 로봇이 출발점 (-2.0, -0.5)에서 한 번도 움직이지 못한 채 재위치 추정을 했고, AMCL이 실제 위치에서 0.6m 떨어진 벽 끝 근처 (-1.6, -0.05)로 수렴했다. 출발점은 위아래가 벽으로 막힌 좁은 통로라 제자리에서 본 스캔만으로는 비슷한 모양의 다른 위치와 구분하기 어렵다.
- **진짜로 길이 막힌 경우(C2)에도 위치 문제로 보고 전역 재위치 추정을 한다.** BT가 볼 수 있는 정보(에러 코드)로는 "위치가 틀려서 경로가 없는 것"과 "정말 길이 없는 것"이 둘 다 208이라 구분이 안 된다. 그 결과 원본보다 늦게 포기하고 위치까지 잃었다.
- **끼임(C1)은 두 BT 모두 빠져나오지 못했다.** Jazzy의 `BackUp`·`Spin`은 충돌 검사를 끌 수 없다.

### 6.4 보완할 점
- AMCL 공분산(`/amcl_pose`의 covariance)이 클 때만 SUCCESS를 내는 조건 노드를 C++ BT 플러그인으로 만들면, 위치 문제와 길 막힘을 구분해 전역 재위치 추정을 꼭 필요할 때만 할 수 있다.
- 6.3절처럼 로봇이 조금 움직인 뒤 재위치 추정을 한 경우만 성공했다. 전역 재위치 추정 전후에 짧게 이동하며 다른 위치의 스캔을 모으면 수렴이 더 안정될 것이다. 다만 위치를 모르는 상태에서 움직이는 것이라 Local Costmap 기준의 충돌 검사가 있는 동작(`DriveOnHeading` 등)을 써야 한다.

---

## 7. 파일 구조

```
Project02/
├── 11_bt/
│   ├── behavior_trees/
│   │   ├── original/                 # /opt 원본 (수정 안 함)
│   │   │   ├── nav2_tree_nodes.xml
│   │   │   ├── navigate_to_pose_w_replanning_and_recovery.xml
│   │   │   └── navigate_through_poses_w_replanning_and_recovery.xml
│   │   └── edit/
│   │       ├── nav2_tree_nodes.xml   # Groot2에서 노드 모델로 먼저 여는 파일
│   │       ├── nav_to.xml            # ★ 수정한 BT (제출물)
│   │       └── nav_thru.xml          # 수정 안 함
│   ├── config/nav2_params.yaml       # BT 경로, AMCL 파티클 수, robot_radius
│   ├── launch/nav_bringup_bt.launch.py
│   ├── package.xml
│   ├── setup.py
│   └── setup.cfg
├── bt_screenshot.png                 # Groot2 BT 스크린샷
├── demo.mp4                          # 시연 영상 (시나리오 A: 원본 → 수정)
└── README.md
```

- 월드와 로봇 스폰은 `9_navigation`, 지도는 `custom_world.yaml`(`261205/map`)을 쓴다.

---

## 8. 실행 방법

### 의존성
```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-turtlebot3-gazebo
export TURTLEBOT3_MODEL=burger
```
Groot2는 수업가이드 E번대로 설치하고 `~/robot_navigation/scripts/groot2` 명령어를 만든다.

### 패키지 배치 및 빌드
```bash
cp -r Project02/11_bt ~/robot_navigation/colcon_ws/src/
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 6_gazebo 9_navigation 11_bt
source install/setup.bash
```
사용자 이름이 `edu46`이 아니면 `11_bt/config/nav2_params.yaml`의 BT 경로 2줄을 본인 경로로 바꾼다.

### 실행 (터미널 3개)
```bash
# 1. 커스텀 월드 + 로봇
ros2 launch 9_navigation my_nav_world.launch.py

# 2. RViz
rviz2

# 3. Nav2 bringup (11_bt의 nav2_params.yaml → edit/nav_to.xml 사용)
ros2 launch 11_bt nav_bringup_bt.launch.py \
    map:=$HOME/robot_navigation/colcon_ws/map/custom_world.yaml \
    use_sim_time:=true autostart:=true
```
RViz에서 **P**(2D Pose Estimate)로 초기 위치를, **G**(2D Goal Pose)로 목표를 찍는다. 시나리오 A는 P를 로봇 위치에 찍되 화살표를 반대 방향으로 끌면 된다.

### 내 BT가 로드됐는지 확인
```bash
ros2 param get /bt_navigator default_nav_to_pose_bt_xml
ros2 service list | grep reinitialize_global_localization   # AMCL 전역 재위치 추정 서비스
ros2 topic echo /behavior_tree_log --field event_log         # 실행 중인 BT 노드 확인
```

### Groot2로 BT 열기
```bash
groot2
```
1. Open File → `~/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav2_tree_nodes.xml`
2. Open File → `~/robot_navigation/colcon_ws/src/11_bt/behavior_trees/edit/nav_to.xml`
3. 수정 후 좌측 Project의 `nav_to` 우클릭 → Save (XML 확인은 Show XML preview)

### 참조한 시스템 파일 (복사만 했고, `/opt` 원본은 수정하지 않음)

| 원본 경로 | 복사 위치 |
|---|---|
| `/opt/ros/jazzy/share/nav2_behavior_tree/nav2_tree_nodes.xml` | `behavior_trees/original/`, `edit/` |
| `/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_to_pose_w_replanning_and_recovery.xml` | `original/`, `edit/nav_to.xml` |
| `/opt/ros/jazzy/share/nav2_bt_navigator/behavior_trees/navigate_through_poses_w_replanning_and_recovery.xml` | `original/`, `edit/nav_thru.xml` |

---

## 9. 참고 사항
- 원본 BT가 망가지면 `original/` 파일을 `edit/`로 다시 복사해 복구한다.
- 전역 재위치 추정은 기존 추정을 버리는 조치라, 맵이 대칭에 가까우면 위치를 오히려 잃을 수 있다(6.3절). 그래서 가장 마지막 단계에 두고 `IsFreeToRotate`로 한 번 더 거른다.
