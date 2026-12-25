# ROKEY Solo Mini-Project: TurtleBot4 RC-Car Autonomous Dispatch, Search, Follow & Dock

4개 선행 팀 레포지토리(`rokey_mini_projects_summary.md`)의 장점을 결합하여 **혼자서 처음부터 끝까지(웹캠 트리거 → 언도킹 → Nav2 출동 → 스텝 회전 탐색 → Depth 기반 추종 → 복귀 및 도킹)** 완주하고 학습·테스트할 수 있도록 구성한 ROS 2 워크스페이스입니다.

---

## 1. 4개 선행 프로젝트 중 최적 조합 선정 이유

| 채택 요소 | 출처 레포지토리 | 선정 이유 |
|---|---|---|
| **단일 PC 모듈형 구조 & 전체 생명주기** | `lhm3185/b-1_mini_project` | 1대 PC에서 Vision + Mission + Control을 바로 실행·학습할 수 있고, `Undock → 이동 → 탐색 → 추종 → 중단/타임아웃 복귀 → Dock`까지 전체 시나리오가 완결되어 있음 |
| **웹캠 경량 가중치 (`webcam_yolo26n.pt`)** | `lhm3185/b-1_mini_project` | 고정 웹캠용으로 학습된 5.2MB 경량 YOLO26n 가중치로 CPU/노트북에서도 빠른 추론 가능 |
| **5프레임 연속 트리거 + `OBSERVE ↔ 30° ROTATE` + Depth 3D + QoS** | `sungyu-sung/a2_mini` | 연속 회전 시 모션 블러로 YOLO 인식률이 떨어지는 문제를 정지 관찰(`0.8s`) ↔ `30°` 스텝 회전으로 해결, `dummy` 오검출 필터링 및 `CompressedImage` + `KEEP_LAST(1)` 적용 |
| **인식/판단/제어 분리 & 0.5초 안전정지 워치독** | `kwakmoonjung/Intel1_mini_proj` + `NODE_ARCHITECTURE.md` | `mission_manager_node`(판단)와 `amr_controller_node`(구동)를 분리해 제어 충돌 방지, `0.5s` 타겟 소실 시 즉시 정지 및 후진 금지(`linear.x >= 0`) 보장 |

---

## 2. 전체 미션 플로우차트

```mermaid
flowchart TD
    A["WAIT_WEBCAM (고정 웹캠 감시: webcam_yolo26n.pt)"] -->|"rc_car 5프레임 연속 (conf >= 0.70)"| B["UNDOCK & BEEP (도킹 해제)"]
    B -->|"UNDOCK_OK"| C["NAV_TO_GOAL (Nav2 감시 포인트 이동)"]
    B -->|"UNDOCK_FAIL"| F["RETURN_AND_DOCK"]
    C -->|"NAV_OK"| D["SEARCH (OBSERVE 0.8s ↔ 30° ROTATE × 12스텝)"]
    C -->|"NAV_FAIL"| F
    D -->|"AMR OAK-D 3프레임 연속 포착"| E["FOLLOW (Depth 0.8m 거리 유지 + 중앙 정렬)"]
    D -->|"360° 탐색 3회 연속 실패"| F
    E -->|"0.5s 타겟 소실 시 안전정지 → 3s 경과"| D
    E -->|"/mission/stop 서비스 또는 follow_sec 만료"| F
    F -->|"Nav2 복귀 후 DOCK_OK"| A
```

---

## 3. 패키지 및 파일 구조

- **`src/solo_amr_vision/`**
  - `webcam_vision_node.py`: 고정 웹캠(`webcam_yolo26n.pt`)에서 `rc_car` 탐지 → `/webcam/detections` 발행 (ROS 토픽 / USB 웹캠 / IP-Webcam 모두 지원)
  - `amr_vision_node.py`: OAK-D RGB + Depth 동기화(`yolo26s` `amr_yolo26s_best.pt`) → `dummy` 제외 및 중앙 40% Depth 패치 기반 3D 좌표(`/rc_car/detection_3d`) 발행
- **`src/solo_amr_mission/`**
  - `state_machine.py`: 순수 파이썬 미션 상태 머신 (`MissionStateMachine`)
  - `follow_controller.py`: 거리 유지 P제어 (`compute_follow_cmd`, 후진 금지) + `StepSearchController`
  - `mission_manager_node.py`: `/mission/state`, `/mission/goal` 발행 및 `/mission/stop`, `/mission/restart` 서비스 제공
  - `amr_controller_node.py`: Undock / Nav2 / Step-Search / Follow(0.5s 안전정지 워치독) / Dock 통합 실행
  - `sim_environment_node.py`: **실물 터틀봇4 없이도 전체 플로우를 검증할 수 있는 오프라인 시뮬레이터**

---

## 4. 빌드 및 테스트 방법 (실물 로봇 없이 노트북에서 바로 테스트)

```bash
cd /home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj
colcon build
source install/setup.bash

# 1) 단위 + ROS 2 E2E 시뮬레이션 통합 테스트 실행
pytest -v src/solo_amr_vision/test src/solo_amr_mission/test

# 2) 오프라인 전체 시뮬레이션 데모 실행 (터미널에서 상태 전이 확인)
ros2 launch solo_amr_mission sim_demo.launch.py
# 다른 터미널에서 중단/복귀 테스트:
ros2 service call /mission/stop std_srvs/srv/Trigger {}
```

---

## 5. 실물 TurtleBot4 연동 실행 (내일 현장 테스트용)

- **네트워크 / 도메인**: `ROS_DOMAIN_ID=122`, TurtleBot4 IP `192.168.108.104`, 네임스페이스 `/robot4`

```bash
export ROS_DOMAIN_ID=122
source /home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/install/setup.bash

# (사전) TurtleBot4 Nav2 / Localization 실행 후:
ros2 launch solo_amr_mission real_mission.launch.py robot_namespace:=/robot4 use_compressed:=true
```
