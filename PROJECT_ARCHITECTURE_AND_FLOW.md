# ROKEY Solo Mini-Project 전체 정리 및 플로우차트

`TW-94-git/rokey_solo_mini_proj` 워크스페이스에 강의안(`day3`)의 **`TurtleBot4Navigator`** 및 **OAK-D RGB+Depth 동기화(`depth_to_3d_ts.py`)** 패턴을 반영해 재구성한 전체 아키텍처·노드·플로우차트 정리 문서입니다.

---

## 1. 시스템 구성 요약 (4개 핵심 노드)

| 패키지 | 노드 | 핵심 역할 | 주요 입력 | 주요 출력 |
| :--- | :--- | :--- | :--- | :--- |
| `solo_amr_vision` | **`webcam_vision_node`** | 고정 웹캠에서 `webcam_yolo26n.pt`로 `rc_car` 탐지 (`dummy` 무시) | USB 웹캠 / ROS 이미지 | `/webcam/detections` (`Detection2DArray`) |
| `solo_amr_vision` | **`amr_vision_node`** | OAK-D `CompressedImage` RGB + `stereo/image_raw` Depth 동기화(`slop=0.1`) + `rgb/camera_info` `K`행렬 역투영 | `/robot4/oakd/rgb/image_raw/compressed`, `/robot4/oakd/stereo/image_raw`, `/robot4/oakd/rgb/camera_info` | `/rc_car/detection_2d`, `/rc_car/detection_3d` (`Detection3DArray`) |
| `solo_amr_mission` | **`mission_manager_node`** | 5프레임/3프레임 연속 판정, 상태 머신(FSM) 전환, 실패 횟수(3회)·타임아웃 관리 | `/webcam/detections`, `/rc_car/detection_2d`, `/mission/action_result`, `/mission/stop`, `/mission/restart` | `/mission/state` (`String`), `/mission/goal` (`PoseStamped`) |
| `solo_amr_mission` | **`amr_controller_node`** | **`TurtleBot4Navigator`** 기반 초기위치·Nav2·도킹/언도킹 + 스텝 회전 탐색 + 근접 추종(`cmd_vel_nav`) 통합 제어 | `/mission/state`, `/mission/goal`, `/rc_car/detection_3d` | `/mission/action_result`, `/robot4/cmd_vel_nav` (`TwistStamped`), `/robot4/cmd_audio` |

---

## 2. 강의안(`day3`) 반영 및 안전 제약

1. **`TurtleBot4Navigator` 기반 제어 (`amr_controller_node.py`)**
   - 시작 시 `getPoseStamped([0.0, 0.0], TurtleBot4Directions.NORTH)` → `setInitialPose()` → `waitUntilNav2Active()` 수행
   - 언도킹(`getDockedStatus()` → `undock()`), 감시 지점/도크 복귀 이동(`startToPose()` + `TaskResult.SUCCEEDED` 확인), 도킹(`dock()`), 중단 시 `cancelTask()` 호출
   - 블로킹 네비게이션 호출은 워커 스레드(`_nav_lock`)에서 실행하여 20Hz 제어 루프가 멈추지 않도록 분리
2. **OAK-D 비전 동기화 (`amr_vision_node.py`)**
   - `CompressedImage` + `Image`(Depth) `ApproximateTimeSynchronizer(slop=0.1)` 동기화
   - `oakd/rgb/camera_info`를 `BEST_EFFORT(depth=1)` QoS로 구독해 `K` 행렬 확보
   - `dummy` 클래스 제외, BBox 중앙 40% 패치 Depth 중앙값으로 `(X, Y, Z)` 계산 (원본 `rgb_msg.header.stamp` 보존)
3. **안전 제약**
   - **후진 금지**: `linear.x = max(0.0, ...)` 유지
   - **0.5s 안전 정지 워치독**: `FOLLOW` 중 `/rc_car/detection_3d`가 `0.5s` 이상 끊기면 즉시 속도 `(0, 0)` 발행

---

## 3. 전체 미션 플로우차트

```mermaid
flowchart TD
    INIT["초기화 (amr_controller_node)<br/>TurtleBot4Navigator.setInitialPose(0,0,NORTH)<br/>waitUntilNav2Active()"] --> WAIT

    WAIT["WAIT_WEBCAM<br/>webcam_vision_node (webcam_yolo26n.pt)<br/>고정 웹캠 rc_car 감시"] -->|"rc_car 5프레임 연속 (conf ≥ 0.70)"| UNDOCK

    UNDOCK["UNDOCK & BEEP<br/>/robot4/cmd_audio 비프음<br/>navigator.undock()"] -->|"UNDOCK_OK"| NAV
    UNDOCK -->|"UNDOCK_FAIL"| DOCK

    NAV["NAV_TO_GOAL<br/>navigator.startToPose(감시 좌표)<br/>Nav2 자율주행 이동"] -->|"NAV_OK"| SEARCH
    NAV -->|"NAV_FAIL"| DOCK

    SEARCH["SEARCH<br/>OBSERVE(0.8s) ↔ 30° ROTATE × 12스텝<br/>amr_vision_node (amr_yolo26s_best.pt)"] -->|"OAK-D rc_car 3프레임 연속"| FOLLOW
    SEARCH -->|"360° 탐색 3회 연속 실패"| DOCK

    FOLLOW["FOLLOW<br/>중앙 40% Depth Z + K행렬 역투영 (X, Z)<br/>0.8m 거리 유지 P제어 (linear.x ≥ 0)"] -->|"0.5s 이상 검출 끊김 → 즉시 정지 (0,0)<br/>3.0s 경과 (lost_timeout)"| SEARCH
    FOLLOW -->|"/mission/stop 또는 제한시간 만료"| DOCK

    DOCK["RETURN_AND_DOCK<br/>navigator.startToPose(도크 앞)<br/>→ navigator.dock()"] -->|"DOCK_OK"| WAIT
    DOCK -->|"DOCK_FAIL"| STOP["STOP (안전 정지)"]
```

---

## 4. 빌드, 테스트 및 실행 명령어

```bash
# 1. 빌드 및 오프라인 테스트 (단위 + ROS 2 E2E 6개)
cd /home/hv-04/Desktop/Mini_project/my_part/rokey_solo_mini_proj
source /opt/ros/jazzy/setup.bash
source ~/venvs/rokey_venv/bin/activate
colcon build --symlink-install
source install/setup.bash
pytest -v src/solo_amr_vision/test src/solo_amr_mission/test

# 2. 오프라인 시뮬레이션 데모
ros2 launch solo_amr_mission sim_demo.launch.py

# 3. 실물 TurtleBot4 (/robot4) 실행
export ROS_DOMAIN_ID=122
ros2 launch solo_amr_mission real_mission.launch.py robot_namespace:=/robot4 use_compressed:=true
```
