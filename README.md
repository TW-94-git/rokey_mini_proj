# ROKEY Solo Mini-Project: TurtleBot4 RC-Car Autonomous Dispatch, Search, Follow & Dock

고정 USB 웹캠과 TurtleBot4(`OAK-D`, `Nav2`, `AMCL`, `Create 3`)를 연동하여 **RC카 출현 감지 → 호모그래피 기반 `map` 좌표 출동 → 즉시 접근·추종(0.60m 유지) → 벡터 예측 소실 복구 → 복귀 및 도킹**까지 수행하는 ROS 2 Jazzy 자율주행 프로젝트입니다.

---

## 1. 적용된 핵심 기술 요약

| 영역 | 적용 기술 | 역할 및 특징 |
| :--- | :--- | :--- |
| **고정 웹캠 인식** | `YOLOv26n` (`webcam_yolo26n.pt`) + 4점 호모그래피(`cv2.findHomography`) | USB 웹캠 자동 감지(`auto`), `rc_car` 5프레임 연속 포착(`dummy` 제외), BBox 하단 중앙 픽셀 → `map (x, y)` 좌표 변환 (`/rc_car/webcam_point`), 구독자 연결 시에만 `/webcam/debug_image` 발행 |
| **로봇 비전 & 3D 측위** | `YOLOv26s` (`amr_yolo26s_best.pt`) + `ByteTrack` + `CUDA FP16(cuDNN)` | OAK-D `CompressedImage` RGB + `stereo/image_raw` Depth 시간 동기화(`ApproximateTimeSynchronizer`, `slop=0.1`, `queue_size=3`), BBox 중앙 40% Depth 중앙값 `Z` 및 `K` 행렬 역투영 `(X, Y, Z)` 계산 |
| **미션 상태 머신 (FSM)** | `MissionStateMachine` (`WAIT_WEBCAM` → `UNDOCK` → `NAV_TO_GOAL` → `SEARCH` / `FOLLOW` → `RETURN_AND_DOCK`) | 웹캠 5프레임 출동, `NAV_TO_GOAL` 이동 중 OAK-D 3프레임 포착 시 즉시 `FOLLOW` 전환(불필요한 회전 생략), 미발견 시에만 `SEARCH` 수행 |
| **자율주행 & 도킹** | `TurtleBot4Navigator` (`SingleThreadedExecutor` 분리) | 시작 시 `setInitialPose(0, 0, NORTH)` + `waitUntilNav2Active()`, `undock()`, `startToPose()`, `cancelTask()`, `dock()` 통합 제어 |
| **근접 추종 & 소실 복구** | 20Hz Soft-Deadband P제어 + EMA 스무딩 + 속도 벡터 예측 | `0.60m` 거리 유지 및 `0.02m` BBox 센터 정밀 주시, 후진 금지(`linear.x >= 0`), `0.5s` 검출 끊김 시 즉시 안전 정지, 소실 시 이동 벡터 `(vel_x, vel_z)` 방향 우선 회전·수색 |

---

## 2. 전체 미션 플로우차트

```mermaid
flowchart TD
    INIT["초기화 (amr_controller_node)<br/>TurtleBot4Navigator.setInitialPose(0,0,NORTH)<br/>waitUntilNav2Active()"] --> WAIT

    WAIT["WAIT_WEBCAM<br/>webcam_vision_node (USB 웹캠 자동 감지, 10 FPS)<br/>rc_car 5프레임 연속 → 호모그래피 map 좌표 변환"] -->|"rc_car 5프레임 연속 (conf ≥ 0.70)"| UNDOCK

    UNDOCK["UNDOCK & BEEP<br/>/robot4/cmd_audio 비프음<br/>navigator.undock()"] -->|"UNDOCK_OK"| NAV
    UNDOCK -->|"UNDOCK_FAIL"| DOCK

    NAV["NAV_TO_GOAL<br/>웹캠 변환 map 좌표 0.30m 앞까지 이동<br/>navigator.startToPose()"] -->|"이동 중 OAK-D 3프레임 포착<br/>(정지 없이 즉시 FOLLOW 전환)"| FOLLOW
    NAV -->|"도착 후 미발견 (NAV_OK)"| SEARCH
    NAV -->|"NAV_FAIL"| DOCK

    SEARCH["SEARCH (못 찾은 경우만)<br/>OBSERVE(0.8s) ↔ 30° ROTATE × 12스텝<br/>amr_vision_node (CUDA FP16 + ByteTrack)"] -->|"OAK-D rc_car 3프레임 연속"| FOLLOW
    SEARCH -->|"360° 탐색 3회 연속 실패"| DOCK

    FOLLOW["FOLLOW<br/>20Hz Soft-Deadband P제어 + EMA 스무딩<br/>0.60m 접근·대기, BBox 센터 주시 (linear.x ≥ 0)"] -->|"0.5s 이상 검출 끊김 → 즉시 정지 (0,0)<br/>3.0s 경과 → 이동 벡터 방향 예측 수색"| SEARCH
    FOLLOW -->|"/mission/stop 또는 제한시간 만료"| DOCK

    DOCK["RETURN_AND_DOCK<br/>navigator.startToPose(0, 0)<br/>→ navigator.dock()"] -->|"DOCK_OK"| WAIT
    DOCK -->|"DOCK_FAIL"| STOP["STOP (안전 정지)"]
```

---

## 3. 패키지 및 문서 구조

- **`src/mini_pjt/`**
  - `webcam_vision_node.py`: USB 웹캠 자동 감지, ROI/호모그래피 변환(`/rc_car/webcam_point`), `/webcam/detections` 발행
  - `amr_vision_node.py`: OAK-D RGB+Depth 동기화 및 3D 좌표(`/rc_car/detection_3d`) 발행
  - `vision_utils.py`: CUDA FP16/cuDNN YOLO+ByteTrack 래퍼, Depth 중앙값 추출, K행렬 역투영
  - `calibrate_webcam_homography.py`: RViz `Publish Point` 자동 연동 4점 호모그래피 보정 도구
  - `set_webcam_roi.py`: 웹캠 바닥 ROI 다각형 지정 도구
- **`src/solo_amr_mission/`**
  - `state_machine.py`: 순수 파이썬 FSM (`MissionStateMachine`)
  - `follow_controller.py`: 0.60m 유지 Soft-Deadband P제어, EMA 스무딩, `StepSearchController`
  - `mission_manager_node.py`: 상태 전환 및 웹캠 `map` 목표 발행
  - `amr_controller_node.py`: `TurtleBot4Navigator` 제어, 20Hz 추종 루프, 벡터 기반 소실 복구, `0.5s` 워치독
  - `sim_environment_node.py`: 오프라인 시뮬레이션 환경 노드
- **문서**
  - [PROJECT_ARCHITECTURE_AND_FLOW.md](./PROJECT_ARCHITECTURE_AND_FLOW.md): 상세 아키텍처 및 플로우차트
  - [TERMINAL_COMMANDS.md](./TERMINAL_COMMANDS.md): Terminator 7분할 레이아웃 기준 실행 순서별 명령어

---

## 4. 빌드, 테스트 및 실행

```bash
cd /home/hv-04/Desktop/Mini_project/my_part/rokey_solo_mini_proj
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
colcon build --symlink-install
source install/setup.bash

# 1) 단위 테스트 실행
pytest -v src/mini_pjt/test src/solo_amr_mission/test/test_state_machine_and_control.py

# 2) 오프라인 시뮬레이션 데모
ros2 launch solo_amr_mission sim_demo.launch.py

# 3) 실물 TurtleBot4 (/robot4) 연동 실행 (상세 순서는 TERMINAL_COMMANDS.md 참고)
export ROS_DOMAIN_ID=122
export ROS_SUPER_CLIENT=False
ros2 launch solo_amr_mission real_mission.launch.py robot_namespace:=/robot4 use_compressed:=true
```
