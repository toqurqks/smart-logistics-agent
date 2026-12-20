# agentic logistics — 연동 체크리스트 & Mock → ROS 2 전환 가이드

`logistics_orchestrator/` 서버는 **실제 장비 없이도 전체 통신·제어 흐름을 검증**할 수 있도록 기본 `Mock` 모드로 동작합니다.
실제 기기(Depth 카메라, Dobot, 컨베이어 벨트, SO-ARM, TurtleBot3)와 팀원(Whisper+LLM) 코드를 연결할 때 아래 `[TODO]` 항목을 순서대로 채워주세요.

---

## 1. 직접 채워야 할 항목 (`[TODO: USER_FILL]`)

| 우선순위 | 파일 경로 | 채워야 할 내용 |
|---|---|---|
| 1 | `logistics_orchestrator/tools/calibrate_tool.py`<br>`logistics_orchestrator/core/calibration.py` | 현장에서 4~6개 기준점 CSV 기록 → `python tools/calibrate_tool.py --csv <파일>.csv`로 행렬 자동 계산 → 출력된 `T_CAMERA_TO_DOBOT`을 `core/calibration.py`에 붙여넣기 후 `IS_CALIBRATED = True` 변경 |
| 2 | `logistics_orchestrator/config.py` | Dobot이 물체를 내려놓을 컨베이어 레일 시작점 실측 좌표(`rail_drop_pose_m`) 입력 |
| 3 | `logistics_interfaces/` | Ubuntu ROS 2 워크스페이스에서 `colcon build --packages-select logistics_interfaces && source install/setup.bash` 실행 |
| 4 | `logistics_orchestrator/adapters/ros2_adapters.py` | `logistics_interfaces` import 및 `ROS2VisionAdapter`, `ROS2DobotAdapter`, `ROS2RailAdapter` 주석 해제 |

---

## 2. 팀원(손영훈)과 합의·연동할 항목 (`[TODO: TEAM_INTEGRATION]`)

| 영역 | 파일 경로 | 합의 및 연동 내용 |
|---|---|---|
| **Whisper + LLM JSON 입력** | `logistics_orchestrator/models/schemas.py`<br>`logistics_orchestrator/api/routes.py` | `POST http://<서버IP>:8000/api/v1/workflow/llm-trigger` JSON 키 및 색상 문자열 규약 확정 |
| **SO-ARM (ACT/Diffusion) 트리거** | `logistics_orchestrator/adapters/ros2_adapters.py` (`ROS2SoArmAdapter`) | 컨베이어 이송 완료 직후 호출할 `/soarm/sort` Action 필드(`job_id`, `color_label`, `loaded_verified` 등) 합의 |
| **TurtleBot3 운반 복귀** | `logistics_orchestrator/adapters/ros2_adapters.py`<br>`logistics_orchestrator/config.py` | `/turtlebot/deliver` Action 인터페이스 및 SLAM 지도 기준 Dobot 복귀 도착점(`turtlebot_home_pose_m`) 합의 |
| **ROS 2 인터페이스 명칭** | `logistics_orchestrator/config.py` | 서비스·액션 이름 최종 확인 |

---

## 3. Mock → ROS 2 전환 방법

### A. 전체 장비를 ROS 2로 전환
```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
cd logistics_orchestrator
ADAPTER_MODE=ros2 uvicorn main:app --host 0.0.0.0 --port 8000
```

### B. 준비된 장비부터 하나씩 점진적으로 전환 (현장 통합 권장)
```bash
cd logistics_orchestrator
VISION_MODE=ros2 DOBOT_MODE=ros2 RAIL_MODE=ros2 SOARM_MODE=mock TURTLEBOT_MODE=mock \
  uvicorn main:app --host 0.0.0.0 --port 8000
```

### C. TurtleBot 단계(STEP 06) ON/OFF
- 실행 시: `ENABLE_TURTLEBOT_STEP=false uvicorn main:app --host 0.0.0.0 --port 8000`
- 실행 중: 웹 대시보드(`http://localhost:8000/`) 체크박스로 즉시 전환

---

## 4. 로컬 Mock 테스트 실행 방법

```bash
cd logistics_orchestrator
pip install -r requirements.txt
uvicorn main:app --reload --host 0.0.0.0 --port 8000
```
- 웹 제어 대시보드: `http://localhost:8000/`
- API 문서(Swagger UI): `http://localhost:8000/docs`
- 자동 테스트: `python -m pytest -v`
