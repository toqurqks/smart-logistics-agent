# 🏭 지능형 무인 자동화 스마트 물류 시스템 (Smart Logistics Agent)

> **LLM 음성 트리거와 고전·모방학습 하이브리드 제어를 결합한 ROS 2 기반 이종 로봇 협업 무인 물류 셀**

---

## 📌 1. 프로젝트 개요

작업자의 자연어 음성 명령을 시작으로 **객체 인식(Depth 비전) → 1차 정밀 파지(Dobot) → 정량 이송(컨베이어) → 2차 적응형 파지(SO-ARM 모방학습) → 자율주행 이송(TurtleBot3)**까지 전 공정을 **ROS 2 중앙 로봇 제어 서버(Orchestrator)**가 상태 감시 및 순차 제어하는 스마트 물류 자동화 시스템입니다.

### 핵심 특징
* **자연어 기반 공정 트리거:** Whisper(STT)와 LLM Tool Calling을 결합하여 작업자의 음성 지시를 구조화된 실행 함수 호출로 변환
* **하이브리드 매니퓰레이션:** 고정밀 3D 좌표 기반 고전 제어(Dobot)와 위치 오차·비정형 환경에 유연한 모방학습(SO-ARM, ACT/Diffusion)의 결합
* **중앙 집중형 순차 제어:** 각 하위 하드웨어 노드의 작업 완료 상태를 중앙 ROS 2 서버가 실시간 감시하고 다음 공정 Action 명령을 하달하는 이벤트 기반 파이프라인

---

## 🔄 2. 시스템 구조 및 동작 흐름

```text
[LLM 음성 에이전트] ──① 작업 시작 함수 호출──▶ [로봇 제어 서버 (ROS 2 Orchestrator)] ◀──② 3D 좌표(x,y,z)── [Depth 카메라 (D435i)]
                                                    │      ▲      │      ▲      │      ▲      │      ▲
                                       ③ 좌표·명령  │      │ ④    │ ⑤    │ ⑥    │ ⑦    │ ⑧    │ ⑨    │ ⑩
                                                    ▼      │      ▼      │      ▼      │      ▼      │
                                                  [  Dobot  ]   [컨베이어 벨트]   [  SO-ARM  ]   [TurtleBot3]
                                                 (1차 파지/적재)   (정량 구간 이송)  (모방학습 파지)  (목표 구역 이송)
```

1. **음성 지시 & 툴 호출:** LLM 에이전트가 음성 명령을 인식하여 로봇 제어 서버의 공정 시작 함수를 호출
2. **비전 인식 & 좌표 치환:** Depth 카메라(RealSense D435i)로부터 물체의 3D 좌표를 수신하고 Dobot 작업 좌표계로 변환
3. **Stage 1 (Dobot):** 서버가 변환된 좌표와 이동 Action 명령을 전송 → Dobot 파지 및 컨베이어 적재 완료 감지
4. **Stage 2 (컨베이어 벨트):** 서버가 벨트 작동 Action 명령 전송 → 정량 이송 완료 감지
5. **Stage 3 (SO-ARM):** 서버가 모방학습 추론 Action 명령 전송 → 벨트 위 물체 파지 및 TurtleBot3 적재 완료 감지
6. **Stage 4 (TurtleBot3):** 서버가 주행 Action 명령 전송 → 목표 위치로 물품 자율주행 이송 완료 보고

---

## 🛠 3. 기술 스택

| 계층 | 사용 기술 |
| :--- | :--- |
| **AI / Vision** | `Intel RealSense D435i` `OpenCV` `YOLO` `PyTorch` `LLM Tool Calling` `ACT / Diffusion Policy` |
| **Voice** | `Whisper (STT)` `TTS` |
| **Robot / ROS** | `ROS 2 (Humble)` `Python` `Dobot` `SO-ARM (LeRobot)` `TurtleBot3` `Nav2` `SLAM` |
| **Communication** | `ROS 2 Action` `ROS 2 Service` `ROS 2 Topic` `USB Serial` `TCP Server/Client` |
| **Mechanical / Sim** | `Onshape` `3D Printing (STL)` `RoboDK` `RViz2` |
| **Frontend / Backend** | `FastAPI` `Uvicorn` `WebSocket` `Vanilla HTML/CSS/JS` `Pydantic` |

---

## 📂 4. 레포지토리 구조

```text
smart-logistics-agent/
├── docs/                       # SW 구조도, 인터페이스 정의표, 캘리브레이션 문서
├── logistics_interfaces/       # [공통] 커스텀 msg, srv, action 정의 패키지
├── logistics_orchestrator/     # [중앙 서버] ROS 2 상태 머신 및 순차 제어 오케스트레이터
├── logistics_voice_llm/        # [음성/LLM] STT 변환 및 LLM 의도 파싱/툴 호출 노드
├── logistics_vision/           # [비전] D435i 객체 검출 및 Hand-Eye 3D 좌표 변환 노드
├── logistics_dobot/            # [Dobot] USB Serial 통신 및 Pick & Place Action 서버
├── logistics_conveyor/         # [컨베이어] 정량 이송 제어 Action 서버
├── logistics_soarm/            # [SO-ARM] LeRobot 모방학습 추론 Action 서버
└── logistics_turtlebot/        # [TurtleBot3] Nav2 자율주행 이송 Action 서버
```

---

## 🚀 5. 설치 및 실행 방법 (Ubuntu / ROS 2 Humble)

### 1) 워크스페이스 클론 및 빌드
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone -b dev https://github.com/toqurqks/smart-logistics-agent.git

cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash
```

### 2) 노드 실행 (예시)
```bash
# 터미널 1: 비전 서비스 노드 (RealSense D435i + YOLO/HSV)
ros2 run logistics_vision vision_node --ros-args -p detector_mode:=hybrid -p device:=cpu

# 터미널 2: Dobot Magician Action 서버 (하드웨어 없을 때 -p mock_mode:=true)
ros2 run logistics_dobot dobot_action_server --ros-args -p port:=/dev/ttyACM0 -p approach_height_mm:=85.0

# 터미널 3 (선택): 컨베이어/SO-ARM/TurtleBot 실기기 연동 전 ROS 2 더미 Action 서버
python3 scripts/mock_ros2_downstream_nodes.py

# 터미널 4: 중앙 관제 웹 서버 (FastAPI + rclpy 브릿지, http://localhost:8000/)
VISION_MODE=ros2 DOBOT_MODE=ros2 RAIL_MODE=ros2 SOARM_MODE=ros2 TURTLEBOT_MODE=ros2 \
  ./scripts/run_ros2_orchestrator.sh
```

---

## 🎯 6. 프로젝트 범위 (Scope)

* **필수 (Must):** 지정된 단일 규격 물체 기준 전체 공정(음성 지시 → Dobot → 컨베이어 → SO-ARM → TurtleBot3 이송) 무인 연동 완주
* **도전 (Challenge):** 다품종(색상·크기별) 객체 선별 확장, 파지 실패 시 자동 재시도(Error Recovery), 실시간 웹 관제 대시보드 연동
* **제외 (Excluded):** 투과·초소형·비정형 등 그리퍼 파지가 불가능한 물체, 복수 물체 동시 적재, 벨트 무정지 고속 연속 파지

---

## 🤝 7. Git 협업 규칙

* **`main`:** 통합 테스트를 통과한 안정화 버전 (직접 Push 금지, PR 병합만 허용)
* **`dev`:** 모듈 간 통합 테스트용 개발 브랜치
* **`feat/<모듈명>`:** 개인 기능 개발 브랜치 (예: `feat/vision-calib`, `feat/dobot-ctrl`, `feat/soarm-policy`)
  1. 작업 전 `dev` 최신화: `git checkout dev && git pull origin dev`
  2. 기능 브랜치에서 개발 후 Push: `git push -u origin feat/<모듈명>`
  3. GitHub에서 **`feat/<모듈명>` → `dev`** 방향으로 Pull Request(PR) 생성