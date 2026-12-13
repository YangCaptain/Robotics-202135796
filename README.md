# Robotics-202135796

가천대학교 **로봇 자율주행: 고수준 판단 및 저수준 제어** 실습 저장소

- 이름: 양다빈
- 학번: 202135796
- 기간: 2026.11.14 ~ 2026.12.13

## 실습 목록

| 날짜 | 폴더 | 주제 | 플랫폼 |
|---|---|---|---|
| 11/14 (토) | [`261114`](./261114) | 개발 환경, Linux CLI, 임베디드 기초, LED 디지털 출력 | Tinkercad (Arduino Uno) |
| 11/15 (일) | [`261115`](./261115) | 버튼 입력, ADC·PWM, 부저, 서보모터 제어 | Tinkercad (Uno) / ESP32 |
| 11/21 (토) | [`261121`](./261121) | UART·I2C 통신, IMU·LiDAR 센서, ROS2 기초 (Pub/Sub) | ESP32 / ROS2 Jazzy |
| 11/22 (일) | [`261122`](./261122) | 노드 체이닝, Launch 파일, 서비스·커스텀 인터페이스 | ROS2 Jazzy |
| 11/28 (토) | [`261128`](./261128) | Physical AI·AMR, LiDAR, Gazebo 장애물 회피 (상태 머신, 탈출 동작) | ROS2 Jazzy / Gazebo |
| 11/29 (일) | [`261129`](./261129) | TF 방송·수신, LaserScan 좌표 변환, LiDAR Mapper, SLAM·Localization | ROS2 Jazzy / Gazebo |
| 12/05 (토) | [`261205`](./261205) | Occupancy Grid·베이즈 갱신, SLAM 사이클, 지도 저장, AMCL, 커스텀 월드, EKF 센서 퓨전, 설정 파일 커스터마이즈 | ROS2 Jazzy / Gazebo / slam_toolbox |
| 12/06 (일) | [`261206`](./261206) | Nav2 자율주행, Lifecycle, Costmap 튜닝, Dijkstra·A*, Pure Pursuit·MPPI, Behavior Tree | ROS2 Jazzy / Gazebo / Nav2 |

## 프로젝트

| 프로젝트 | 폴더 | 주제 | 플랫폼 |
|---|---|---|---|
| Project #1 | [`Project01`](./Project01) | LiDAR 기반 장애물 회피 주행 (실제 로봇, 주행 영상 포함) | ESP32 (Arduino) |
| Project #2 | [`Project02`](./Project02) | Behavior Tree 복구 행동 설계 (`nav_to.xml`, Groot2, 시연 영상 포함) | ROS2 Jazzy / Gazebo / Nav2 |
| 최종 프로젝트 | [`FinalProject`](./FinalProject) | 시뮬레이션 자율주행 통합 + PCB 로봇 ESP32 micro-ROS 펌웨어 (발표 자료 PDF 포함) | ROS2 Jazzy / Nav2 / ESP-IDF |

## 수업 후 복습

[`After_Class_study`](./After_Class_study): 12월 12~13일에 저장소 전체를 다시 보면서 찾은, 예전 실습에서 고쳐야 할 부분을 고친 코드. 원래 제출 폴더는 수정하지 않고 그대로 두었다.

| 폴더 | 원래 실습 | 고친 내용 |
|---|---|---|
| [`After_Class_study/261114`](./After_Class_study/261114) | [`261114`](./261114) | 이론 오류 수정·재정리, 실험 과정·결과 분석, `.ino` sketch, `millis()` 깜빡이기 |
| [`After_Class_study/261115`](./After_Class_study/261115) | [`261115`](./261115) | 버튼 풀업/풀다운 불일치, 디바운스, 서보 떨림, 이론 재정리, 실험 과정·결과 분석 |
| [`After_Class_study/261122`](./After_Class_study/261122) | [`261122`](./261122) | `move_robot_client` 실행 오류, 빠진 processor 노드·launch 파일, flake8 |

## 저장소 구조

```
Robotics-202135796/
├── README.md          # 저장소 소개 (이 파일)
├── 261114/            # 개발 환경, 임베디드 기초
├── 261115/            # 센서·액추에이터 제어
├── 261121/            # 센서 통신, ROS2 기초
│   ├── Arduino/       # IMU, LiDAR, 모터 테스트 코드
│   └── 1_pubsub/      # ROS2 talker / listener 패키지
├── 261122/            # ROS2 서비스
│   ├── custom_interfaces/   # 커스텀 msg / srv 정의
│   └── 2_srvmsg/            # 서비스 서버 / 클라이언트 패키지
├── 261128/            # LiDAR 장애물 회피 노드 (simple_oa, simple_yaw_oa, simple_yaw_escape_oa)
├── 261129/            # TF 실습, tf_listener_laser, lidar_mapper, TF 트리 PDF
├── 261205/            # SLAM, 커스텀 월드, 센서 퓨전
│   ├── 5_slam/            # SLAM 원클릭 launch, random_motion
│   ├── 6_gazebo/          # 커스텀 월드 (custom.world) launch
│   ├── 7_sensor_fusion/   # EKF (robot_localization) + SLAM launch
│   ├── 8_custom_config/   # /opt 설정을 패키지로 옮긴 커스텀 SLAM
│   └── map/               # 저장한 지도 (.pgm / .yaml)
├── 261206/            # Nav2 자율주행
│   ├── 9_navigation/      # 커스텀 월드 + 브리지(cmd_vel: Twist) 설정
│   ├── 10_costmap/        # nav2 bringup + nav2_params.yaml 튜닝
│   ├── *.rviz             # Global / Local Costmap RViz 설정
│   └── dijkstra_astar.py  # Dijkstra / A* 비교
├── Project01/         # 실제 로봇 장애물 회피 주행
│   ├── DriveCode/     # ESP32 주행 코드 (DriveCode.ino)
│   ├── DriveVideo.mp4 # 주행 영상
│   └── algorithm.png  # 알고리즘 의사코드
├── Project02/         # Behavior Tree 복구 행동
│   ├── 11_bt/         # BT 패키지 (behavior_trees/edit/nav_to.xml, nav2_params.yaml, launch)
│   ├── bt_screenshot.png
│   └── demo.mp4       # 시연 영상
├── FinalProject/      # 최종 프로젝트
│   ├── docs/          # 발표 자료 (pdf, pptx), 이미지, 시연 영상 5개
│   └── robot_navigation/
│       ├── colcon_ws/ # final_project 패키지, BT, 지도, RViz 설정
│       ├── firmware/  # ESP32 micro-ROS 펌웨어 (main.cpp)
│       └── scripts/   # arduino-ide, groot2, idfsh
└── After_Class_study/ # 수업 후 복습 (예전 실습 수정본, 원래 폴더는 그대로)
    ├── 261114/        # ledPin, ledBlinkMillis sketch + 이론 재정리
    ├── 261115/        # 버튼·ADC·부저·서보 sketch 7개 + 이론 재정리
    └── 261122/        # 1_pubsub(processor, launch 추가), 2_srvmsg, custom_interfaces
```

각 폴더의 README에 이론적 배경, 핵심 기술, 실험 과정, 결과 분석, 실행 방법을 정리했습니다.

## 개발 환경

- Ubuntu 24.04, ROS2 Jazzy
- Gazebo + TurtleBot3 (burger), RViz2
- slam_toolbox, Nav2 (nav2_bringup), robot_localization, Groot2
- Arduino IDE 2.x + esp32 by Espressif 보드 패키지
- ESP-IDF v5.5.5 + micro-ROS (최종 프로젝트 펌웨어)
- 보드: ESP32 (D1 R32), Arduino Uno (Tinkercad 시뮬레이션)
