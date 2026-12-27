# turtlebot4_tracking

![turtlebot4_tracking demo](assets/demo_banner.gif)

## ROKEY Solo Mini-Project: TurtleBot4 RC-Car 자율 출동·탐색·추종·도킹

고정 USB 웹캠과 TurtleBot4(`OAK-D`, `Nav2`, `AMCL`, `Create 3`)를 연동하여 **RC카 출현 감지 → 호모그래피 기반 `map` 좌표 출동 → 낮은 `dummy` 장애물 이중 인식 & `costmap` 회피 → 즉시 접근·추종(`0.60m`) → 벡터 예측 소실 복구 → 복귀 및 도킹**까지 단독으로 완주하는 ROS 2 Jazzy 프로젝트입니다.

---

## 1. 동작 흐름 플로우차트

```mermaid
flowchart TD
    INIT["초기화 (amr_controller_node)<br/>TurtleBot4Navigator.setInitialPose(0,0,NORTH)<br/>waitUntilNav2Active()"] --> WAIT

    WAIT["WAIT_WEBCAM<br/>webcam_vision_node (USB 웹캠 자동 감지, 10 FPS)<br/>rc_car 5프레임 연속 → 호모그래피 map 좌표 변환<br/>dummy → /dummy/obstacles (PointCloud2, 2Hz) 발행"] -->|"rc_car 5프레임 연속 (conf ≥ 0.70)"| UNDOCK

    UNDOCK["UNDOCK & BEEP<br/>/robot4/cmd_audio 비프음<br/>navigator.undock()"] -->|"UNDOCK_OK"| NAV
    UNDOCK -->|"UNDOCK_FAIL"| DOCK

    NAV["NAV_TO_GOAL<br/>웹캠 변환 map 좌표 0.30m 앞까지 이동<br/>(dummy_layer costmap 우회, navigator.startToPose)"] -->|"이동 중 OAK-D 3프레임 포착<br/>(정지 없이 즉시 FOLLOW 전환)"| FOLLOW
    NAV -->|"도착 후 미발견 (NAV_OK)"| SEARCH
    NAV -->|"NAV_FAIL"| DOCK

    SEARCH["SEARCH (못 찾은 경우만)<br/>OBSERVE(0.8s) ↔ 30° ROTATE × 12스텝<br/>amr_vision_node (CUDA FP16 + ByteTrack + /dummy/obstacles_amr)"] -->|"OAK-D rc_car 3프레임 연속"| FOLLOW
    SEARCH -->|"360° 탐색 3회 연속 실패"| DOCK

    FOLLOW["FOLLOW<br/>20Hz Soft-Deadband P제어 + EMA 스무딩<br/>0.60m 접근·대기, BBox 센터(±0.02m) 주시 (linear.x ≥ 0)"] -->|"0.5s 이상 검출 끊김 → 즉시 정지 (0,0)<br/>3.0s 경과 → 이동 벡터 방향 예측 수색"| SEARCH
    FOLLOW -->|"/mission/stop 또는 제한시간 만료"| DOCK

    DOCK["RETURN_AND_DOCK<br/>navigator.startToPose(0, 0)<br/>→ navigator.dock()"] -->|"DOCK_OK"| WAIT
    DOCK -->|"DOCK_FAIL"| STOP["STOP (안전 정지)"]
```

---

## 2. 사용된 기술 요약

| 영역 | 사용된 기술 | 핵심 내용 |
| :--- | :--- | :--- |
| **고정 웹캠 인식 & 좌표** | `YOLOv26n` + 4점 호모그래피(`cv2.findHomography`) | USB 웹캠 자동 선택(`auto`), `rc_car` 5프레임 트리거, RViz `Publish Point` 자동 연동 4점 보정으로 `map (x, y)` 변환(`/rc_car/webcam_point`), 구독자 있을 때만 `/webcam/debug_image` 발행 |
| **낮은 장애물 회피** | `PointCloud2` (이중 소스) + 전용 `dummy_layer` | 웹캠(`/dummy/obstacles`) + OAK-D(`/dummy/obstacles_amr`) 2Hz 발행(`radius: 0.20m`), `scan` 레이어와 `dummy_layer`(`clearing: false`, `observation_persistence: 5.0s`)를 분리해 LiDAR 간섭 방지, `inflation_radius: 0.25`, `cost_scaling_factor: 4.0`, `BaseObstacle.scale: 0.20`, `global_costmap.update_frequency: 2.0Hz` |
| **로봇 3D 비전** | `YOLOv26s` + `ByteTrack` + `CUDA FP16(cuDNN)` | OAK-D `CompressedImage` RGB + `stereo/image_raw` Depth 동기화(`slop=0.1`, `queue_size=3`), BBox 중앙 40% Depth 중앙값 + `K` 행렬 3D 역투영 |
| **자율주행 & 상태 머신** | `TurtleBot4Navigator` + `MissionStateMachine` | `SingleThreadedExecutor` 분리, `setInitialPose`, `undock`, `startToPose`, `cancelTask`, `dock` 통합 제어, 이동 중 포착 시 즉시 `FOLLOW` 전환 |
| **추종 제어 & 안전** | 20Hz Soft-Deadband P제어 + EMA + 벡터 예측 | `0.60m` 유지, 후진 금지(`linear.x ≥ 0`), `0.5s` 안전 정지 워치독, 소실 시 직전 이동 벡터 `(vel_x, vel_z)` 방향 우선 수색 |

---

## 3. 사용해야 하는 터미널 & 실행 명령어 (Terminator 7분할 기준)

| 순서 | 터미널 | 역할 | 실행 명령어 |
| :---: | :--- | :--- | :--- |
| **1** | `[6] Ping` | 로봇 연결 확인 | `ping -c 3 192.168.108.104` |
| **2** | `[5] SSH` | `/scan` 확인 (안 뜨면 서비스 재시작) | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`ros2 daemon stop && ros2 daemon start && ros2 topic hz /robot4/scan`<br>*(안 뜨면 `ssh ubuntu@192.168.108.104` → `turtlebot4-service-restart`)* |
| **3** | `[7] Extra` | 언도킹 (Undock) | `export ROS_SUPER_CLIENT=False`<br>`ros2 action send_goal /robot4/undock irobot_create_msgs/action/Undock "{}"` |
| **4** | `[2] Local` | 지도 & AMCL | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`ros2 launch turtlebot4_navigation localization.launch.py namespace:=/robot4 map:=$HOME/Desktop/Mini_project/maps/map.yaml` |
| **5** | `[3] Rviz` | RViz 실행 & `2D Pose Estimate` | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`ros2 launch turtlebot4_viz view_navigation.launch.py namespace:=/robot4` |
| **5-1** | `[1] TeleOps` | *(최초 1회)* 4점 호모그래피 보정 / *(선택)* ROI 지정 | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`python3 /home/hv-04/Desktop/Mini_project/my_part/solo_project/rokey_solo_mini_proj/src/mini_pjt/mini_pjt/calibrate_webcam_homography.py`<br>*(선택: `python3 .../set_webcam_roi.py`)* |
| **6** | `[4] Nav` | Nav2 실행 (`dummy_layer` costmap 포함) | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`ros2 launch turtlebot4_navigation nav2.launch.py namespace:=/robot4 params_file:=/home/hv-04/Desktop/Mini_project/my_part/solo_project/rokey_solo_mini_proj/src/solo_amr_mission/config/nav2_with_dummy.yaml` |
| **7** | `[7] Extra` | 미션 실행 | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate`<br>`source ~/turtlebot4_ws/install/setup.bash`<br>`source /home/hv-04/Desktop/Mini_project/my_part/solo_project/rokey_solo_mini_proj/install/setup.bash`<br>`export ROS_SUPER_CLIENT=False`<br>`ros2 launch solo_amr_mission real_mission.launch.py robot_namespace:=/robot4 use_compressed:=true` |
| **8** | `[1] TeleOps` | 웹캠 인식 화면 (`rqt_image_view`) | `source ~/.bashrc && source ~/venvs/rokey_venv/bin/activate && export ROS_SUPER_CLIENT=False`<br>`ros2 run rqt_image_view rqt_image_view /webcam/debug_image` |

### 기타 유용한 명령어
* **빌드 & 단위 테스트**:
  ```bash
  cd /home/hv-04/Desktop/Mini_project/my_part/solo_project/rokey_solo_mini_proj
  colcon build --symlink-install && source install/setup.bash
  pytest -v src/mini_pjt/test src/solo_amr_mission/test/test_state_machine_and_control.py
  ```
* **AMR(OAK-D) 카메라 확인**:
  ```bash
  ros2 run rqt_image_view rqt_image_view /robot4/oakd/rgb/image_raw --ros-args -p image_transport:=compressed
  # Depth / 수신 주기 확인
  ros2 run rqt_image_view rqt_image_view /robot4/oakd/stereo/image_raw
  ros2 topic hz /robot4/oakd/rgb/image_raw/compressed
  ```
* **오프라인 시뮬레이션 데모**: `ros2 launch solo_amr_mission sim_demo.launch.py`
* **미션 중단 & 자동 복귀**: `ros2 service call /mission/stop std_srvs/srv/Trigger {}`
* **수동 도킹**: `ros2 action send_goal /robot4/dock irobot_create_msgs/action/Dock "{}"`
* **비상 수동 키보드 조종** (`[7]` 미션 종료 후): `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p stamped:=true -r /cmd_vel:=/robot4/cmd_vel`
