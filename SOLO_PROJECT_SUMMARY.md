# 단독 프로젝트 정리 문서 (`TW-94-git/rokey_solo_mini_proj`)

4개의 선행 ROKEY 미니프로젝트(`rokey_mini_projects_summary.md`)를 분석해 최적의 조합을 도출하고, **혼자서 처음부터 끝까지 구현·테스트·학습**할 수 있도록 완성한 단독 프로젝트 요약 문서입니다.

- **GitHub 레포지토리**: https://github.com/TW-94-git/rokey_solo_mini_proj
- **로컬 워크스페이스**: `/home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj`

---

## 1. 4개 선행 프로젝트 비교 및 최적 조합 선정 이유

| 출처 레포지토리 | 채택한 핵심 요소 | 선정 이유 |
|---|---|---|
| **#2 `lhm3185/b-1_mini_project`** | 단일 PC 모듈 구조 + 전체 미션 생명주기 + `webcam_yolo26n.pt` (5.2MB) | 1대의 PC에서 전체 흐름을 바로 실행·학습할 수 있으며, `Undock → 이동 → 탐색 → 추종 → 중단/타임아웃 복귀 → Dock`까지 시나리오가 가장 완결됨 |
| **#1 `sungyu-sung/a2_mini`** | 5프레임 연속 웹캠 트리거 + `OBSERVE ↔ 30° ROTATE` 스텝 탐색 + OAK-D Depth 3D + QoS | 연속 회전 시 모션 블러로 YOLO 인식률이 떨어지는 문제를 정지 관찰(`0.8s`) ↔ `30°` 회전으로 해결하고, `dummy` 필터링 및 `CompressedImage` + `KEEP_LAST(1)`로 Wi-Fi 지연 개선 |
| **#4 `kwakmoonjung/Intel1_mini_proj` + `NODE_ARCHITECTURE.md`** | 판단(`mission_manager`)과 제어(`amr_controller`) 분리 + `0.5s` 안전정지 워치독 | 제어권 충돌을 원천 차단하고, 타겟 신호가 `0.5s` 이상 끊기면 즉시 정지하며 추종 중 후진 금지(`linear.x >= 0`) 보장 |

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

## 3. 패키지 및 학습 포인트 안내

### ① `src/solo_amr_vision/` (비전 인식 계층)
- **`webcam_vision_node.py`**: 고정 웹캠(`webcam_yolo26n.pt`)에서 `rc_car` 탐지 → `/webcam/detections` 발행 (ROS 토픽 / USB 웹캠 / IP-Webcam 모두 지원)
- **`amr_vision_node.py`**: OAK-D RGB + Depth 동기화(`amr_yolo26s_best.pt`) → `dummy` 제외 및 중앙 40% Depth 기반 `/rc_car/detection_3d` 발행
- **`vision_utils.py`**: Depth 추출, K행렬 역투영, YOLO 추론/ByteTrack 래퍼

### ② `src/solo_amr_mission/` (판단·제어·시뮬레이션 계층)
- **`state_machine.py`**: 순수 파이썬 상태 머신 (`MissionStateMachine`) — ROS 없이도 로직 학습/단위 테스트 가능
- **`follow_controller.py`**: 거리 유지 P제어 (`compute_follow_cmd`, 후진 금지) + 스텝 회전 탐색기 (`StepSearchController`)
- **`mission_manager_node.py`**: `/mission/state`, `/mission/goal` 발행 및 `/mission/stop`, `/mission/restart` 서비스 제공
- **`amr_controller_node.py`**: `Undock`, `NavigateToPose`, `SEARCH`, `FOLLOW`(`0.5s` 안전정지 워치독), `Dock` 통합 실행
- **`sim_environment_node.py`**: **실물 TurtleBot4 없이도 노트북에서 전체 시나리오를 실행·검증할 수 있는 가상 환경 노드**

---

## 4. 추천 학습 순서

1. [state_machine.py](file:///home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/src/solo_amr_mission/solo_amr_mission/state_machine.py)로 상태 전이 조건(`5프레임`, `3프레임`, `3회 실패`, 타임아웃) 파악
2. [follow_controller.py](file:///home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/src/solo_amr_mission/solo_amr_mission/follow_controller.py)로 `OBSERVE ↔ ROTATE` 제어와 `0.8m` 거리 유지 P제어 수식 확인
3. [vision_utils.py](file:///home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/src/solo_amr_vision/solo_amr_vision/vision_utils.py)로 Depth 중앙값 추출 및 K행렬 3D 역투영 복습
4. [mission_manager_node.py](file:///home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/src/solo_amr_mission/solo_amr_mission/mission_manager_node.py) ↔ [amr_controller_node.py](file:///home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj/src/solo_amr_mission/solo_amr_mission/amr_controller_node.py) 간 토픽/서비스 통신 흐름 확인

---

## 5. 빌드, 테스트 및 실행 명령어

```bash
cd /home/jtw/.gemini/antigravity/scratch/rokey_solo_mini_proj
colcon build
source install/setup.bash

# 1) 단위 + ROS 2 E2E 통합 테스트 (6개 전체 통과)
pytest -v src/solo_amr_vision/test src/solo_amr_mission/test

# 2) 노트북 오프라인 시뮬레이션 데모 실행
ros2 launch solo_amr_mission sim_demo.launch.py
# 다른 터미널에서 중단/복귀 테스트:
ros2 service call /mission/stop std_srvs/srv/Trigger {}

# 3) 실물 TurtleBot4 연동 실행 (ROS_DOMAIN_ID=122, IP 192.168.108.104)
export ROS_DOMAIN_ID=122
ros2 launch solo_amr_mission real_mission.launch.py robot_namespace:=/robot4 use_compressed:=true
```
