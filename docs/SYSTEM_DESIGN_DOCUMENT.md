# 시스템 설계 문서 (SDD: System Design Document)

- **프로젝트명**: `turtlebot4_tracking` (`TW-94-git/rokey_turtlebot_project`)
- **버전**: `1.0`
- **플랫폼**: Ubuntu 24.04 · ROS 2 Jazzy · Python 3.12 · TurtleBot4 (`Create 3` · `OAK-D` · `RPLIDAR`)

---

## 1. Project Overview

### 1-1. 목적 및 배경
고정 USB 웹캠과 자율 이동 로봇(TurtleBot4)을 연동하여 **RC카(`rc_car`) 출현 감지 → 호모그래피 기반 `map` 좌표 출동 → LiDAR 빔 아래 낮은 장애물(`dummy`) 회피 → 즉시 접근·추종(`0.60m`) → 소실 시 벡터 예측 복구 → 자동 복귀·도킹**까지 전 과정을 자동화하는 폐루프 시스템입니다.

### 1-2. 요구사항 요약 (`Where · When · What`)

| 구분 | ID | 요구사항 내용 | 적용 위치 / 모듈 |
| :--- | :---: | :--- | :--- |
| **Business** | BR-01 | 지정된 경기장 내 RC카 출현 시 사람의 수동 개입 없이 로봇이 출동·추종하고 임무 종료 시 도킹 스테이션으로 자동 복귀해야 한다. | 전체 시스템 |
| **Business** | BR-02 | LiDAR 사각지대에 위치한 낮은 `dummy` 장애물과의 충돌을 방지하고 안전하게 우회해야 한다. | `mini_pjt` + `Nav2` |
| **System (What)** | SR-01 | 고정 웹캠으로 `rc_car`를 감지(신뢰도 `≥ 0.70`, 5프레임 연속)하면 `map (x, y)` 좌표로 변환해 출동 트리거를 발생시킨다. | `webcam_vision_node`, `mission_manager_node` |
| **System (What)** | SR-02 | TurtleBot4의 OAK-D RGB+Depth를 시간 동기화(`slop=0.1`)하여 타겟의 3D 좌표를 추정하고 `0.60m` 거리를 유지하며 추종한다. | `amr_vision_node`, `amr_controller_node` |
| **System (What)** | SR-03 | `dummy`는 추종 타겟에서 제외하고 2 Hz `PointCloud2`로 발행해 전용 `dummy_layer`에 반영한다. | `webcam_vision_node`, `amr_vision_node`, `nav2_with_dummy.yaml` |
| **System (When)** | SR-04 | 타겟 검출이 `0.5s` 이상 끊기면 즉시 정지(`0, 0`)하고, `3.0s` 경과 시 직전 이동 벡터 방향 우선 수색 후 360° 스텝 탐색으로 전환한다. | `amr_controller_node`, `mission_manager_node` |
| **System (When)** | SR-05 | 추종 중 후진을 금지(`linear.x ≥ 0`)하며, 360° 탐색 3회 연속 실패, `/mission/stop` 호출, 또는 제한시간(`600s`) 만료 시 복귀·도킹한다. | `follow_controller.py`, `state_machine.py` |
| **System (Where)** | SR-06 | 무거운 연산(`YOLO26`, `Nav2`, `AMCL`, `RViz`, 고정 USB 웹캠)은 PC에서 수행하고, 라즈베리파이는 센서 드라이버·브리지·Discovery Server만 담당한다. | PC ↔ TurtleBot4 (`turtle08` Wi-Fi) |

---

## 2. System Design Specifications

### 2-1. Deep Learning Model
- **고정 웹캠 (`webcam_yolo26n.pt`, `5.1 MB`)**: 상시 감시(`10 FPS`) 부하를 최소화하기 위한 초경량 모델
- **AMR OAK-D (`amr_yolo26s_best.pt`, `19.4 MB`)**: 7개 YOLO 모델(`60 epochs`) 비교 학습에서 **`mAP@50-95 = 0.9763` (1위)**, **`F1 = 0.9936`**, **최저 Validation Box Loss(`0.2280`)**를 달성한 `yolo26s` 채택
- **추론 가속**: `CUDA FP16` (cuDNN) 반정밀도 추론, 입력 해상도 `imgsz = 640`

### 2-2. Hardware Specifications
| 장비 | 역할 | 주요 사양 / 연결 |
| :--- | :--- | :--- |
| **TurtleBot4 (`Create 3`)** | 자율 이동 플랫폼 · 도킹 · 오디오 | `robot4` 네임스페이스 (`/robot4/*`) |
| **OAK-D 스테레오 카메라** | 타겟 3D 인식 및 근접 `dummy` 감지 | `rgb/image_raw/compressed` + `stereo/image_raw` |
| **RPLIDAR** | 2D SLAM/AMCL 및 벽체 장애물 감지 | `/robot4/scan` (~10 Hz) |
| **고정 USB 웹캠** | 경기장 상단 전체 영역 감시 | PC 직접 연결 (`auto` 감지, `10 FPS`) |
| **PC (워크스테이션)** | AI 추론, 상태 머신, Nav2, RViz 실행 | Ubuntu 24.04, CUDA GPU |

### 2-3. Software & Communication Technologies
- **미들웨어**: ROS 2 Jazzy (`rmw_fastrtps_cpp`, Discovery Server, `ROS_DOMAIN_ID=122`)
- **내비게이션**: Nav2 (`AMCL`, `NavFn`, `SimpleSmoother`, `DWBLocalPlanner`, `costmap_2d`)
- **트래킹/영상**: Ultralytics `YOLO26`, `ByteTrack`, OpenCV (`cv2.findHomography`), `message_filters` (`ApproximateTimeSynchronizer`)
- **대역폭 최적화**: `CompressedImage` 전송, 센서 QoS `BEST_EFFORT` + `KEEP_LAST(1)`, 디버그 이미지 구독자 조건부 발행

---

## 3. System Design Diagram

### 3-1. 4계층 시스템 아키텍처 (Static Structure)

<p align="center">
  <img src="../assets/system_architecture.jpg" width="760" alt="turtlebot4_tracking 4-Layer System Architecture">
</p>

### 3-2. 알고리즘 플로우 차트 (Dynamic Logic Flow)

<p align="center">
  <img src="../assets/system_flowchart.jpg" width="760" alt="turtlebot4_tracking Algorithm Flow Chart">
</p>

---

## 4. Detail Description (Function & Dataflow)

### 4-1. 핵심 노드별 기능 (Function)

| 패키지 | 노드 | 핵심 기능 |
| :--- | :--- | :--- |
| `mini_pjt` | `webcam_vision_node` | 고정 USB 웹캠 감지(`10 FPS`), ROI·면적(2.5%) 필터링, 4점 호모그래피 `map` 좌표 변환, `dummy` 2 Hz `PointCloud2` 발행 |
| `mini_pjt` | `amr_vision_node` | OAK-D RGB+Depth 동기화(`slop=0.1`, `queue_size=3`), `YOLO26s` + `ByteTrack`, 중앙 40% Depth 중앙값 3D 역투영, `dummy` 2 Hz 발행 |
| `amr_mission` | `mission_manager_node` | `MissionStateMachine` 기반 상태 전이(5프레임 출동, 3프레임 포착, 탐색 3회 한도, 타임아웃, `/mission/stop`) |
| `amr_mission` | `amr_controller_node` | `TurtleBot4Navigator`(별도 `SingleThreadedExecutor`) 기반 언도킹·`startToPose`·도킹, 스텝 탐색(`0.8s ↔ 30°`), 20 Hz P제어·EMA 추종 |

### 4-2. 인터페이스 및 데이터 흐름 (Dataflow)

| 토픽 / 서비스 / 액션 | 타입 | 송신 → 수신 | 주기 / 비고 |
| :--- | :--- | :--- | :--- |
| `/webcam/detections` | `vision_msgs/Detection2DArray` | `webcam_vision_node` → `mission_manager_node` | `10 Hz` (`rc_car` 2D 검출) |
| `/rc_car/webcam_point` | `geometry_msgs/PointStamped` | `webcam_vision_node` → `mission_manager_node` | 호모그래피 `map (x, y)` |
| `/dummy/obstacles` | `sensor_msgs/PointCloud2` | `webcam_vision_node` → `Nav2 dummy_layer` | `2 Hz`, 8점 링(`r=0.20m`) |
| `/webcam/debug_image` | `sensor_msgs/Image` | `webcam_vision_node` → `rqt_image_view` | 구독자 있을 때만 발행 |
| `/rc_car/detection_2d` | `vision_msgs/Detection2DArray` | `amr_vision_node` → `mission_manager_node` | 3프레임 포착 판정용 |
| `/rc_car/detection_3d` | `vision_msgs/Detection3DArray` | `amr_vision_node` → `amr_controller_node` | 카메라 광학 프레임 `(X, Y, Z)` |
| `/dummy/obstacles_amr` | `sensor_msgs/PointCloud2` | `amr_vision_node` → `Nav2 dummy_layer` | `2 Hz`, 8점 링(`r=0.20m`) |
| `/mission/state` | `std_msgs/String` | `mission_manager_node` → `amr_controller_node` | 상태 전이 명령 |
| `/mission/goal` | `geometry_msgs/PoseStamped` | `mission_manager_node` → `amr_controller_node` | `map` 목표 좌표 (`0.30m` 앞) |
| `/mission/action_result` | `std_msgs/String` | `amr_controller_node` → `mission_manager_node` | `UNDOCK/NAV/DOCK` 성공·실패 |
| `/mission/stop` | `std_srvs/Trigger` | 사용자 → `mission_manager_node` | 미션 중단 및 복귀·도킹 |
| `/robot4/cmd_vel_nav` | `geometry_msgs/TwistStamped` | `amr_controller_node` → `Create 3` | `FOLLOW`/`SEARCH` 속도 (`20 Hz`) |
| `/robot4/cmd_audio` | `irobot_create_msgs/AudioNoteVector` | `amr_controller_node` → `Create 3` | 출동 알림 비프음 |
| `/robot4/undock`, `/robot4/dock` | `irobot_create_msgs/action/*` | `amr_controller_node` ↔ `Create 3` | `TurtleBot4Navigator` 호출 |

---

## 5. Testing and Integration Plan (V-Model)

### 5-1. 테스트 매트릭스 및 결과

| V-Model 단계 | 대응 설계 | 테스트 파일 / 방법 | 기대 결과 (Expected) | 실제 결과 (Actual) |
| :--- | :--- | :--- | :--- | :--- |
| **Unit Test** | Detailed Design (Detection) | `src/mini_pjt/test/test_vision.py` (3개) | 타겟/무시 클래스 분리, 3D 역투영, ROI·호모그래피 정확 변환 | **3 / 3 PASS** |
| **Unit Test** | Detailed Design (Control) | `src/amr_mission/test/test_state_machine_and_control.py` (4개) | 전체 상태 전이, 탐색 3회 한도 복귀, 후진 금지·센터 정렬, 스텝 회전 주기 | **4 / 4 PASS** |
| **Integration Test** | High Level Design | `src/amr_mission/test/test_full_mission_ros2.py` (1개) | `mission_manager` + `amr_controller` + `sim_environment` E2E 완주 | **1 / 1 PASS** |
| **System Test** | System Requirements | 실물 `robot4` + 고정 웹캠 + RViz + `rqt_image_view` | 출동 → `dummy_layer` 우회 → 추종(`0.60m`) → 소실 복구 → 복귀·도킹 | 실물 시연 영상(`assets/demo_banner.gif`) 검증 |
| **Acceptance Test** | Business Requirements | 오프라인 데모(`sim_demo.launch.py`) + 실물 통합 주행 | 사용자 개입 없이 전체 사이클 완주 및 `/mission/stop` 즉시 복귀 | 통과 |

> 최신 검증 결과: `colcon build --symlink-install` (2/2 성공), `py_compile` 통과, YAML 3종 검증 통과, **`pytest` `8 passed in 1.21s`**.
