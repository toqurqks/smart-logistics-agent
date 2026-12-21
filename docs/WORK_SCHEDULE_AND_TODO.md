# 🗓️ Smart Logistics Agent — 작업 현황 & 일정별 실행 계획 (12/20 ~ 12/24)

> **최종 목표 일정**
> - **12/23 (수) 오후까지:** 전 공정 통합 완성, 동작 예외 안정화, **테스트·시연 영상 촬영 완료 (Hard Deadline)**
> - **12/24 (목):** 최종 발표 및 평가

---

## ✅ 1. 지금까지 완료된 작업 (12/20 일요일 기준)

### 중앙 관제 웹 서버 틀 구현 (`logistics_orchestrator/`, 담당: 김태수)
기기(Depth 카메라·Dobot·컨베이어·SO-ARM·TurtleBot)가 없는 환경에서도 통신·제어·웹 Fallback을 검증할 수 있는 **Python FastAPI 기반 중앙 관제 서버**를 완성했습니다.

- [x] **6단계 순차 제어 상태 머신 (`core/state_machine.py`)**
  - `IDLE → DETECTING → DOBOT_PICK_PLACE → RAIL_TRANSFER → SOARM_SORT → [선택] TURTLEBOT_DELIVERY → COMPLETED`
  - 단계별 타임아웃, 장비 준비 상태(`is_ready()`) 점검, 중복 작업 차단(`409 Conflict`), 비상 정지(`ABORTED`), 초기화(`RESET`) 구현
  - **TurtleBot 단계(STEP 06) ON/OFF 토글** 지원 (`config.py` 및 웹 UI 체크박스)
- [x] **이중 입력 구조 (`api/routes.py`, `models/schemas.py`)**
  - **Whisper + LLM JSON 수신 엔드포인트**: `POST /api/v1/workflow/llm-trigger` (`[TODO: TEAM_INTEGRATION]` 표기, 한글 색상/상품명 매핑 및 중단 명령 지원)
  - **음성 실패 대비 웹 수동 제어(Fallback)**: `POST /api/v1/workflow/manual-trigger` 및 내장 웹 대시보드 (`static/index.html`)
- [x] **Depth 카메라 → Dobot 좌표 변환 틀 (`core/calibration.py`)**
  - 4×4 동차 변환 행렬(`T_CAMERA_TO_DOBOT`), 미세 오프셋(`FINE_OFFSET_M`), Dobot 안전 작업 영역 제한(`DOBOT_WORKSPACE_LIMITS_M`), `m → mm` 변환기 구현 (임시 더미값 및 `[TODO: USER_FILL]` 표기)
- [x] **Mock ↔ ROS 2 점진적 전환 어댑터 (`adapters/`)**
  - Mock 시뮬레이터(`mock_adapters.py`) + ROS 2 Humble `rclpy` Service/Action 클라이언트 스텁(`ros2_adapters.py`) 분리
  - 장비별 개별 모드 지정(`VISION_MODE`, `DOBOT_MODE`, `RAIL_MODE`, `SOARM_MODE`, `TURTLEBOT_MODE`)으로 준비된 장비부터 하나씩 실기기 전환 가능
- [x] **검증 완료 (`tests/test_server.py` + 브라우저 E2E 테스트)**
  - 자동화 테스트 **5/5 통과** (수동 6단계, TurtleBot OFF + LLM JSON, 장애 409 차단/복구, LLM 중단, WebSocket 실시간 스트림)
  - 브라우저 실제 클릭 테스트 통과 (빨강/파랑/전체 다중 사이클, 좌표 변환 표시, 비상 정지, 장애 복구)

---

## 📋 2. 남은 일정별 상세 To-Do List

### Day 1 — 12/21 (월): 인터페이스 확정 · 좌표 변환 · 단위 테스트

#### 오전 (09:00 ~ 12:30) — 팀 합의 & 물리 셋업
- [ ] **[공통]** Depth 카메라 거치대, Dobot 베이스, 컨베이어 레일 위치를 **테이프로 바닥에 고정**
- [ ] **[공통]** 동일 LAN / `ROS_DOMAIN_ID` 통일 후 PC 간 `ros2 node list` / `ros2 action list` 상호 통신 확인
- [ ] **[공통]** `logistics_interfaces` 커스텀 `.srv` / `.action` 메시지 필드명 확정
  - `/vision/detect_object`, `/dobot/pick_place`, `/rail/transfer`, `/soarm/sort`, `/turtlebot/deliver`
- [ ] **[손영훈 → 김태수 지원]** SO-ARM 학습 완료 전 통신 테스트용 **더미 `/soarm/sort` Action 서버** 준비
- [ ] **[김태수]** 작업대 위 4~6개 기준점에서 `(카메라 3D 좌표, Dobot 수동 티칭 좌표)` 쌍 측정

#### 오후 (13:30 ~ 18:00) — Hand-Eye 캘리브레이션 & 장비 단위 검증
- [ ] **[김태수]** 4×4 변환 행렬 계산 후 `logistics_orchestrator/core/calibration.py` 입력 (`IS_CALIBRATED = True`)
- [ ] **[김태수]** 안전 2단계 파지 테스트:
  - 1차: `FINE_OFFSET_M` `dz = +0.030m`(+3cm) 허공 정지 위치 확인 (충돌 방지)
  - 2차: `dz` 5mm씩 하강 보정 후 빨간/파란 블록 위치 변경하며 5회 이상 파지 검증
- [ ] **[김태수]** Dobot → 컨베이어 시작점 실측 좌표를 `config.py`(`rail_drop_pose_m`)에 입력
- [ ] **[김태수]** Vision, Dobot, Rail 각각의 ROS 2 Service/Action 서버 단위 테스트 완료
- [ ] **[손영훈]** Whisper STT + LLM Tool Calling JSON 호출 테스트 (`POST /api/v1/workflow/llm-trigger`) & SO-ARM 텔레오퍼레이션 데이터 수집/학습 진행

---

### Day 2 — 12/22 (화): 웹 서버 ↔ 실기기 단계별 연동 & 첫 전체 통합

> 장비별 환경변수로 하나씩 `mock → ros2`로 전환하며 검증합니다. (`docs/INTEGRATION_CHECKLIST.md` 참고)

#### 오전 (09:00 ~ 12:30) — 전반부 공정(Vision → Dobot → 컨베이어) 실기기 연계
- [ ] **[김태수]** `adapters/ros2_adapters.py`의 `[TODO: USER_FILL]` 주석 해제 및 커스텀 인터페이스 연결
- [ ] **[김태수]** 1단계: `VISION_MODE=ros2` → 웹 버튼 클릭 시 실제 카메라/Dobot 변환 좌표 UI 표시 확인
- [ ] **[김태수]** 2단계: `VISION_MODE=ros2 DOBOT_MODE=ros2` → 실제 픽킹 & 컨베이어 시작점 적재 5회 연속 테스트
- [ ] **[김태수]** 3단계: `RAIL_MODE=ros2` 추가 → 적재 완료 후 컨베이어 자동 이송 및 SO-ARM 작업 영역 정지 확인
- [ ] **[김태수]** 컨베이어 종점에 **물리 스토퍼/가이드** 보강 (SO-ARM 모방학습 위치 편차 최소화)

#### 오후 (13:30 ~ 18:00) — 후반부(SO-ARM · TurtleBot) 연계 & 첫 전체 사이클 완주
- [ ] **[공통]** 4단계: `SOARM_MODE=ros2`, `ENABLE_TURTLEBOT_STEP=false`로 두고 **감지 → Dobot → 레일 → SO-ARM 트리거** 완주 확인 (더미 Action → 학습된 ACT/Diffusion 모델 교체)
- [ ] **[손영훈]** SO-ARM 모방학습 정책(ACT/Diffusion) 추론 정확도 검증 & TurtleBot3 SLAM/Nav2 복귀 노드 단위 검증
- [ ] **[공통]** 5단계: `ENABLE_TURTLEBOT_STEP=true`, `TURTLEBOT_MODE=ros2`로 **6단계 전체 첫 통합 사이클** 동작 확인
- [ ] **[공통]** Whisper+LLM JSON 입력 → 전체 공정 시작 및 웹 수동 버튼 Fallback 동시 검증

---

### Day 3 — 12/23 (수): 장애 안정화 · 통합 반복 · 시연 영상 촬영 완료 (DEADLINE)

#### 오전 (09:00 ~ 12:30) — 실제 동작 문제 점검 & 타임아웃 튜닝
- [ ] **[공통]** 정상 1사이클 3~5회 측정 후 `config.py`의 단계별 `timeout_*_sec`를 실측 평균의 1.5~2배로 튜닝
- [ ] **[김태수]** 아래 [3. 현장 동작 장애 인지 및 조치 기준](#3-현장-동작-장애-인지-및-조치-기준) 항목별 실제 점검 및 보완
- [ ] **[공통]** 빨간 블록(상품 A) / 파란 블록(상품 B) 연속 5회 이상 무중단 시연 성공률 확인
- [ ] **[공통]** 강제 실패/비상정지(`ABORT`) → 수동 정리 → `RESET` → 재실행 복구 리허설 2회 이상

#### 오후 (13:30 ~ 18:00) — 테스트·시연 영상 촬영 완료 & 최종 정리
- [ ] **[공통]** **시연 영상 필수 컷 촬영 완료** (아래 [4. 영상 촬영 체크리스트](#4-1223-수-시연-영상-촬영-체크리스트) 참조)
- [ ] **[공통]** 현장 시연 변수 대비 **무편집 원테이크 성공 백업 영상 최소 2본** 확보
- [ ] **[공통]** 최종 발표 PPT에 시연 영상·성공률·소요 시간·트러블슈팅 결과 반영
- [ ] **[공통]** 코드 정리 후 `dev → main` PR 병합 및 최종 GitHub 점검

---

### Day 4 — 12/24 (목): 최종 발표 및 평가
- [ ] 발표 리허설 및 현장 시연(또는 백업 영상) 준비 완료
- [ ] 최종 발표 및 Q&A 진행

---

## 🛠️ 3. 현장 동작 장애 인지 및 조치 기준

| 동작 장애 유형 | 인지 방법 (감지 기준) | 조치 및 복구 방향 |
|---|---|---|
| **Depth 값 0 / 노이즈 / 조명 반사** | `z == 0` 또는 `DOBOT_WORKSPACE_LIMITS_M` 이탈 (`WorkspaceRangeError`) | 비전 노드 3~5프레임 중앙값(Median) 필터 적용, 이동 전 자동 차단 후 재시도 |
| **Dobot 헛집기 / 이동 중 블록 낙하** | 흡착·그리퍼 피드백 실패 또는 픽킹 직후 카메라 재촬영 시 블록 잔존 | 하강 속도·흡착 대기시간(0.3~0.5초) 확보, 실패 시 `ERROR` 정지 후 재배치·`RESET` |
| **컨베이어 블록 걸림 / 이탈 / 미도착** | 종점 센서 미감지 → `timeout_rail_sec` 타임아웃 | 레일 가이드 부착·속도 하향, 타임아웃 시 즉시 정지 및 `ERROR` 전환 |
| **SO-ARM(ACT/Diffusion) 헛손질 / 무한 추론** | `loaded_verified=False` 또는 `timeout_soarm_sec` 초과 | 종점 물리 스토퍼·조명을 학습 환경과 동일하게 고정, 타임아웃 시 Action Cancel + 홈 복귀 |
| **USB 시리얼 끊김 / 특정 ROS 2 노드 다운** | 단계 시작 전 `is_ready()`(Action 서버 무응답) 실패 | 후속 단계 진입 자동 차단, 웹 로그에 오류 장비 표시 → 해당 노드 재기동 후 `RESET` |
| **충돌 위험 / 궤적 이탈 (비상 상황)** | 작업자 육안 이상 감지 | **1차:** 웹 `⛔ 비상 정지 (ABORT)` / **2차:** 하드웨어 물리 비상정지 스위치 차단 |

---

## 🎬 4. 12/23 (수) 시연 영상 촬영 체크리스트

- [ ] **Cut 1 — 전체 무편집 원테이크 (메인 영상)**: 한국어 음성 명령 → 대시보드 실시간 상태 전이 → Depth 인식 → Dobot 픽킹·적재 → 컨베이어 이송 → SO-ARM 분류·적재 → TurtleBot 복귀 → `COMPLETED`
- [ ] **Cut 2 — 색상별 분류 시연**: 빨간 블록(상품 A)과 파란 블록(상품 B)이 서로 다른 구획으로 분류되는 장면 클로즈업
- [ ] **Cut 3 — 웹 수동 제어(Fallback) & 실시간 관제**: 음성 없이 웹 대시보드 버튼 클릭만으로 동일 공정이 실행되고 카메라↔Dobot 변환 좌표·실시간 로그가 갱신되는 화면 녹화
- [ ] **Cut 4 — 안전 정지 및 복구 시연**: 작업 중 `ABORT` 비상 정지 → 안전 잠금(중복 시작 차단) → `RESET` 복구
- [ ] **촬영 확인**: 화면 녹화(웹 대시보드) + 로봇 전체 화각(스마트폰/삼각대) 동시 촬영 후 영상 재생·음성 싱크 점검
