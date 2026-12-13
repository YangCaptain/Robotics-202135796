# 261122 복습 — 노드 체이닝, Launch, 서비스 다시 확인하기

원래 실습: [`261122`](../../261122) (README, `2_srvmsg`, `custom_interfaces`), [`261121/1_pubsub`](../../261121/1_pubsub)

수업이 끝난 뒤 저장소를 다시 확인하다가 261122 README에 적은 내용 중 실제로는 실행되지 않거나 저장소에 없는 것을 찾았다. 원래 폴더는 그대로 두고 여기서 고쳤다.

## 1. 찾은 문제

| 파일 | 문제 | 원인 |
|---|---|---|
| `2_srvmsg/move_robot_client.py` | `ros2 run 2_srvmsg move_robot_client 0 0 0 5` 실행하면 바로 `NameError: name 'client' is not defined` | `main()`에서 노드를 `node`로 만들고 `client.send_request()`로 불렀다. `import sys`도 없었다 |
| `move_robot_client.py`, `move_robot_server.py` | `if __name__ =='__main--':` | 오타. `ros2 run`은 `setup.py`의 `모듈:main`을 직접 부르기 때문에 이 오타가 있어도 실행은 됐다. 하지만 `python3 파일.py`로 실행하면 아무것도 안 된다 |
| `1_pubsub` (261121 폴더) | 261122 README 2.1·3.1·4절에서 설명한 processor 노드와 launch 파일이 저장소에 없다 | 수업 PC에서 만들고 커밋하지 않았다. 결과 사진(`processor.png`)만 남았다 |
| `custom_interfaces/package.xml` | `<depend>interfaces_pkg_name</depend>` | 수업 자료의 예시 문구를 지우지 않았다. 실제로 없는 패키지 이름이다(빌드는 된다) |
| `1_pubsub`, `2_srvmsg` 전체 | `colcon test`의 flake8 검사 실패 (14개, 40개) | 빈 줄 개수, 빈 줄의 공백, import 순서, 큰따옴표 같은 코드 스타일 |

README 5절에 MoveRobot 결과를 "기대 결과로 확인한다"라고 적었던 것도 사실은 client가 실행되지 않아서 확인하지 못한 것이었다.

## 2. 고친 내용

### 2.1 `move_robot_client.py`
```python
import sys          # 추가: sys.argv 를 쓰려면 필요

def main():
    if len(sys.argv) < 5:          # 추가: 인자가 모자라면 사용법만 출력
        print('usage: ros2 run 2_srvmsg move_robot_client x y theta distance')
        return

    rclpy.init()
    node = MoveRobotClient()
    response = node.send_request(...)   # client -> node
    ...
    node.get_logger().info(...)          # client -> node
```
- 쓰지 않는 `import math`를 지우고, `'Waitng'` 오타와 `'__main--'` 오타를 고쳤다.

### 2.2 processor 노드와 launch 파일 (새로 작성)
원래 코드는 남아 있지 않아서 README 3.1절 설명과 `processor.png`의 출력 형식(`"HELLO ROS2: 30 | elapsed=30s (even)"`)을 보고 다시 만들었다.

- `1_pubsub/processor.py`
  - `/demo_topic`을 구독하고, 받은 문자열을 대문자로 바꾼다. 문자열 끝의 숫자(경과 시간)로 짝/홀을 판별한다. 결과를 `/processed_topic`으로 발행한다.
  - 타이머 없이 콜백 안에서 바로 publish한다(event 기반).
- `1_pubsub/launch/pubsub_chain.launch.py`
  - talker → processor → listener 순서로 실행한다(`RegisterEventHandler` + `OnProcessStart`).
  - listener 코드는 `/demo_topic` 그대로 두고, launch에서 `remappings=[('/demo_topic', '/processed_topic')]`로 연결만 바꿨다. README 5절의 "토픽 리매핑" 방법을 실제로 적용한 것이다.
  - 수업 때처럼 `ExecuteProcess`로 `gnome-terminal`을 여는 대신 `launch_ros`의 `Node`를 썼다. 그래서 터미널 프로그램이 없는 환경에서도 실행되고, 리매핑도 인자로 줄 수 있다.
- `setup.py`: `processor` 실행 이름과 `launch/` 설치 경로를 추가했다. `package.xml`: `launch`, `launch_ros` 의존성을 추가했다.

### 2.3 나머지
- `move_robot_server.py`: `'__main--'` 오타와 로그 끝의 `]]` 오타를 고쳤다. 계산 부분은 그대로다.
- `custom_interfaces/package.xml`: `interfaces_pkg_name` 줄을 삭제했다.
- flake8: 함수·클래스 사이 빈 줄 2개, 빈 줄의 공백 삭제, import 순서(표준 라이브러리 → 외부 패키지 알파벳 순), 작은따옴표로 통일. 코드 동작은 바꾸지 않았다.

## 3. 확인 결과 (WSL Ubuntu 24.04 + ROS 2 Jazzy, 새 워크스페이스)

- `colcon build`: 3개 패키지 성공
- `colcon test`: 6개 테스트, 실패 0개 (원래 폴더는 `1_pubsub`, `2_srvmsg` 모두 flake8 실패)

**MoveRobot** (`x' = x + d·cosθ`, `y' = y + d·sinθ`)

| 요청 `x y theta distance` | 결과 | 확인 |
|---|---|---|
| `0 0 0 5` | x=5.00, y=0.00, success=True | 정면으로 5 이동 |
| `0 0 1.57 5` | x=0.00, y=5.00, success=True | 90° 방향으로 5 이동 |
| `1 2 0.785 2` | x=2.41, y=3.41, success=True | 1 + 2·cos45° = 2.41, 2 + 2·sin45° = 3.41 |
| `0 0 0 -1` | x=0.00, y=0.00, success=False | 서버 로그 `Invalid distance: -1.0` |
| 인자 없음 | `usage: ...` 출력 후 종료 | 인자 개수 확인을 새로 추가했다 |

**AddTwoInts**: `add_ints_client 3 5` → `Sum: 8` (원래 코드도 정상)

**talker → processor → listener** (`ros2 launch 1_pubsub pubsub_chain.launch.py`)
```
[talker]:    Publishing: "Hello ROS2: 2"
[processor]: Processed: "HELLO ROS2: 2 | elapsed=2s (even)"
[listener]:  Received: "HELLO ROS2: 2 | elapsed=2s (even)"
```
프로세스는 talker → processor → listener 순서로 시작됐다.

## 4. 실행 방법

### 의존성
- Ubuntu 24.04 + **ROS 2 Jazzy** (`rclpy`, `std_msgs`, `launch`, `launch_ros`)
- `custom_interfaces`는 이 폴더에 포함 (`2_srvmsg`보다 먼저 빌드됨)

### 빌드와 실행
```bash
cp -r After_Class_study/261122/{1_pubsub,2_srvmsg,custom_interfaces} ~/robot_navigation/colcon_ws/src/
cd ~/robot_navigation/colcon_ws
colcon build --packages-select 1_pubsub custom_interfaces 2_srvmsg
source install/setup.bash

# 노드 체이닝
ros2 launch 1_pubsub pubsub_chain.launch.py

# MoveRobot
ros2 run 2_srvmsg move_robot_server                  # 터미널 1
ros2 run 2_srvmsg move_robot_client 0 0 1.57 5       # 터미널 2
```
원래 `261121/1_pubsub`, `261122/*` 패키지와 이름이 같으므로 같은 워크스페이스에는 한쪽만 넣는다.

## 5. 배운 점
- `ros2 run`이 된다고 파이썬 파일이 맞는 것은 아니다. `if __name__` 오타처럼 entry point 덕분에 가려지는 실수가 있다.
- "기대 결과"를 적기 전에 직접 실행해서 확인해야 한다. 실행했다면 `NameError`를 바로 발견했을 것이다.
- 만든 파일은 수업이 끝나기 전에 바로 커밋해야 한다. processor 노드는 사진만 남고 코드는 사라졌다.

## 6. 기타 참고 사항
- 원래 제출물(`261121/1_pubsub`, `261122/`)은 수정하지 않았다. 이 폴더는 수업 후 복습이다.
- `pubsub_chain.launch.py`는 터미널 창을 따로 열지 않고 한 터미널에 세 노드의 로그를 같이 출력한다. 노드별로 보고 싶으면 `ros2 run`으로 하나씩 실행하고, listener는 `--ros-args -r /demo_topic:=/processed_topic`으로 리매핑한다.
- MoveRobot의 `theta`는 라디안이다 (90° = 1.57).
