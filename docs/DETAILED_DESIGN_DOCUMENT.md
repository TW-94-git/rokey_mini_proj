# 상세 설계 문서 (DDD: Detailed Design Document)

- **프로젝트명**: `turtlebot4_tracking` (`TW-94-git/rokey_turtlebot_project`)
- **버전**: `1.0`
- **구성**: **Sprint 1 — Detection Alert** (`mini_pjt`) / **Sprint 2 — AMR Controller** (`amr_mission`)

---

## 1. Overview
본 문서는 [`SYSTEM_DESIGN_DOCUMENT.md`](./SYSTEM_DESIGN_DOCUMENT.md)에서 정의한 4계층 구조를 바탕으로, 두 핵심 스프린트(**Detection Alert**, **AMR Controller**)의 내부 알고리즘, 의사코드(Pseudo-code), 오차 감소 기법 및 예외 처리를 정의합니다.

---

## 2. Sprint 1 — Detection Alert (`mini_pjt`)

### 2-1. 모듈 1: 고정 웹캠 감시 (`webcam_vision_node.py`)
- **역할**: 경기장 상단 USB 웹캠(`auto` 감지, `10 FPS`)으로 `rc_car`와 `dummy`를 탐지하고, 4점 호모그래피로 `map (x, y)` 좌표로 변환합니다.
- **오탐지 방지 및 최적화**:
  1. `conf_threshold = 0.70` (배경 오탐지 차단)
  2. `roi_polygon` 다각형 필터 (`set_webcam_roi.py`, BBox 하단 중앙 `(cx, y2)` 기준)
  3. `max_car_area_ratio = 0.025` (화면 면적 2.5% 초과 대형 물체 제거)
  4. `ignore_classes = ['dummy']` (추종 타겟 제외, `2 Hz` 8점 링 `PointCloud2`로만 `/dummy/obstacles` 발행)
  5. 구독자 수 확인(`get_subscription_count() > 0`) 후에만 `/webcam/debug_image` 인코딩·발행

#### Pseudo-code
```text
INIT webcam_vision_node:
    Load YOLO26n weights (webcam_yolo26n.pt), roi_polygon, homography_matrix (H)
    Open USB webcam (auto) or subscribe /webcam/image_raw

ON_FRAME (bgr, stamp):
    detections = YOLO26n.detect(bgr, conf=0.70)
    detections = filter_by_roi_bottom_center(detections, roi_polygon)
    detections = filter_by_max_area(detections, target_classes, max_ratio=0.025)

    targets, primary = select_target(detections, target=['rc_car','car'], ignore=['dummy'])
    PUBLISH /webcam/detections (targets)

    IF primary exists AND H is calibrated:
        (map_x, map_y) = project_homography(H, primary.cx, primary.y2)
        PUBLISH /rc_car/webcam_point (map_x, map_y, frame='map')

    IF H is calibrated AND elapsed >= 0.5s (2 Hz):
        dummy_pts = [project_homography(H, d.cx, d.y2) for d in detections if d.cls == 'dummy']
        IF dummy_pts not empty:
            PUBLISH /dummy/obstacles (8-point ring, radius=0.20m, z=0.20m)

    IF /webcam/debug_image has subscribers:
        Draw ROI polygon, BBox labels -> PUBLISH /webcam/debug_image
```

### 2-2. 모듈 2: AMR OAK-D 3D 인식 (`amr_vision_node.py`)
- **역할**: 로봇 전방 OAK-D의 RGB(`CompressedImage`)와 Depth(`stereo/image_raw`)를 시간 동기화해 `rc_car`의 3D 좌표를 추정하고 `dummy`를 `PointCloud2`로 발행합니다.
- **Depth 오차 감소 및 동기화 전략**:
  - `ApproximateTimeSynchronizer` (`queue_size=3`, `slop=0.1`)로 RGB/Depth 타임스탬프 정합
  - 단일 픽셀 대신 **BBox 중앙 40% 영역(`patch_ratio=0.40`)의 Depth 중앙값**을 사용해 외곽 배경 노이즈 배제
  - 카메라 내부 행렬 `K` (`fx, fy, cx, cy`) 기반 3D 역투영 (`X = (u - cx) * Z / fx`, `Y = (v - cy) * Z / fy`)
  - `ByteTrack` 기반 `active_track_id` 우선 유지 (`lost_reset_frames=15`)로 복수 객체 검출 시 타겟 튐 방지

#### Pseudo-code
```text
INIT amr_vision_node:
    Load YOLO26s weights (amr_yolo26s_best.pt, CUDA FP16 + ByteTrack)
    Subscribe rgb/image_raw/compressed & stereo/image_raw (BEST_EFFORT, KEEP_LAST=1)
    Sync with ApproximateTimeSynchronizer(queue_size=3, slop=0.1)
    Subscribe oakd/rgb/camera_info -> store K matrix

ON_SYNCED_FRAME (rgb_msg, depth_msg):
    IF K is None: RETURN
    bgr = decode_image(rgb_msg)
    detections = YOLO26s.track(bgr, conf=0.40)

    targets, primary, active_track_id = select_target(
        detections, target=['rc_car','car'], ignore=['dummy'], active_track_id
    )
    PUBLISH /rc_car/detection_2d (targets)

    IF primary exists:
        depth_m = median_depth(depth_msg, primary.bbox, patch_ratio=0.40)
        IF depth_m is valid:
            (X, Y, Z) = backproject_3d(primary.center, depth_m, K)
            PUBLISH /rc_car/detection_3d (X, Y, Z)

    IF elapsed >= 0.5s (2 Hz):
        dummy_3d = [localize_3d(d, depth_msg, K) for d in detections if d.cls == 'dummy']
        IF dummy_3d not empty:
            PUBLISH /dummy/obstacles_amr (8-point horizontal ring, radius=0.20m)
```

---

## 3. Sprint 2 — AMR Controller (`amr_mission`)

### 3-1. 상태 머신 설계 (`mission_manager_node.py`, `state_machine.py`)

| 현재 상태 | 전이 조건 | 다음 상태 |
| :--- | :--- | :--- |
| `WAIT_WEBCAM` | 웹캠 `rc_car` **5프레임 연속** 검출 (`conf ≥ 0.70`) | `UNDOCK` |
| `UNDOCK` | `UNDOCK_OK` / `UNDOCK_FAIL` | `NAV_TO_GOAL` / `RETURN_AND_DOCK` |
| `NAV_TO_GOAL` | 이동 중 OAK-D **3프레임 연속** 포착 | `FOLLOW` (즉시 전환) |
| `NAV_TO_GOAL` | 도착 후 미발견 (`NAV_OK`) / `NAV_FAIL` | `SEARCH` / `RETURN_AND_DOCK` |
| `SEARCH` | OAK-D **3프레임 연속** 포착 / 360° 탐색 **3회 실패** | `FOLLOW` / `RETURN_AND_DOCK` |
| `FOLLOW` | 타겟 소실 `3.0s` 경과 | `SEARCH` |
| `FOLLOW` | `/mission/stop` 또는 제한시간(`600s`) 만료 | `RETURN_AND_DOCK` |
| `RETURN_AND_DOCK` | `DOCK_OK` / `DOCK_FAIL` | `WAIT_WEBCAM` / `STOP` |

### 3-2. 제어 알고리즘 (`amr_controller_node.py`, `follow_controller.py`)
- **초기화 및 액션 분리**: 전용 `SingleThreadedExecutor`에서 `TurtleBot4Navigator`를 실행하여 `setInitialPose(0, 0, NORTH)` → `waitUntilNav2Active()` → `undock()` / `startToPose()` / `cancelTask()` / `dock()` 수행
- **목표 출동 (`NAV_TO_GOAL`)**: 웹캠이 보낸 `map` 좌표에서 **0.30m 앞(standoff)**을 목표로 `startToPose()` 호출, `dummy_layer`가 반영된 Nav2 경로로 우회 이동
- **스텝 회전 탐색 (`SEARCH`)**: 모션 블러 방지를 위해 **`OBSERVE(0.8s)` ↔ `30° ROTATE` × 12스텝(360°)** 반복 (최대 3회)
- **근접 추종 (`FOLLOW`, 20 Hz)**:
  - 목표 거리 `desired_distance_m = 0.60m`, 수평 데드밴드 `±0.02m`
  - Soft-Deadband P제어 + EMA 스무딩(`alpha=0.45`)
  - **후진 금지**: `linear.x = max(0.0, linear_x)`
  - **안전 정지 워치독**: `/rc_car/detection_3d`가 `0.5s` 이상 끊기면 즉시 `(0.0, 0.0)` 발행
  - **벡터 예측 복구**: 소실 시 직전 이동 벡터 `(vel_x, vel_z)` 방향으로 우선 회전 후 `SEARCH` 진입

#### Pseudo-code
```text
INIT amr_controller_node:
    Start dedicated SingleThreadedExecutor for TurtleBot4Navigator
    navigator.setInitialPose([0.0, 0.0], NORTH)
    navigator.waitUntilNav2Active()

CONTROL_TIMER (20 Hz):
    IF state == FOLLOW:
        IF time_since_last_det_3d >= 0.5s:
            PUBLISH cmd_vel_nav (0.0, 0.0)   # 안전 정지 워치독
            RETURN
        (X, Z) = latest_detection_3d         # X: 우측(+), Z: 전방(+)
        raw_v = kp_linear * (Z - 0.60)       # 0.60m 접근·유지
        raw_w = -kp_angular * deadband(X, 0.02)
        v = max(0.0, ema(raw_v, alpha=0.45)) # 후진 금지 + EMA 스무딩
        w = ema(raw_w, alpha=0.45)
        PUBLISH cmd_vel_nav (v, w)

    ELSE IF state == SEARCH:
        (ang_z) = step_search_controller.update(now)
        # 0.8s 정지 관찰(ang_z=0) <-> 30 deg 회전(0.6 rad/s) x 12스텝
        PUBLISH cmd_vel_nav (0.0, ang_z)

ON_STATE_CHANGE (new_state):
    IF new_state == UNDOCK:
        PUBLISH /robot4/cmd_audio (beep)
        RUN thread: navigator.undock() -> PUBLISH /mission/action_result
    ELSE IF new_state == NAV_TO_GOAL:
        RUN thread: navigator.startToPose(goal_pose)
        # 이동 중 FOLLOW 전환 시 navigator.cancelTask() 즉시 호출
    ELSE IF new_state == RETURN_AND_DOCK:
        PUBLISH cmd_vel_nav (0.0, 0.0)
        RUN thread: navigator.startToPose(dock_origin) -> navigator.dock()
    ELSE IF new_state == STOP:
        PUBLISH cmd_vel_nav (0.0, 0.0)
```

---

## 4. 예외 및 장애 처리 요약
| 예외 상황 | 처리 방식 |
| :--- | :--- |
| `OAK-D` 카메라 `CameraInfo` 미수신 | `K` 행렬 확보 전 3D 역투영을 건너뛰어 `ZeroDivisionError` 방지 |
| `Depth` 값이 `0`/`NaN`/비정상 | 유효 픽셀만 중앙값 추출, 실패 시 프레임 무시 |
| `NAV_TO_GOAL` 도중 타겟 조기 포착 | `cancelTask()`로 Nav2 작업을 즉시 취소하고 정지 없이 `FOLLOW` 전환 |
| 추종 중 `0.5s` 검출 끊김 | 즉시 정지 `(0.0, 0.0)`, `3.0s` 경과 시 벡터 예측 수색 후 `SEARCH` 전환 |
| `UNDOCK` / `NAV` 실패 | `RETURN_AND_DOCK`으로 안전 복귀 |
| `DOCK` 실패 | `STOP` 상태 진입 및 속도 명령 `0` 유지 |
| LiDAR 빔이 낮은 `dummy`를 통과 | `dummy_layer` 분리 (`clearing: false`, `observation_persistence: 5.0s`) |
