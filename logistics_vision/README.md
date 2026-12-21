# `logistics_vision` — RealSense D435i + YOLO 3D 객체 인식 패키지

Intel RealSense D435i(`pyrealsense2`)의 Color-Depth 정합 프레임에서 YOLO로 물체를 검출하고,
중앙값 Depth 필터링 + 역투영(`rs2_deproject_pixel_to_point`)으로 `camera_color_optical_frame` 기준 3D 좌표 `(x, y, z) m`를 추출합니다.

---

## 1. 카메라 연결 확인

```bash
rs-enumerate-devices --compact
```

USB 3.0 연결 및 장치 인식(Intel RealSense D435I 등)이 출력되어야 합니다.

---

## 2. 오전 현장 검증: 실시간 3D 좌표 확인 (ROS 2 없이 바로 실행)

```bash
cd logistics_vision

# 1) 커스텀 YOLO 가중치가 있는 경우
python3 -m logistics_vision.verify_camera_3d --model /path/to/best.pt --target ALL

# 2) 커스텀 가중치 학습 전 (기본 yolov8n.pt + 단색 블록 HSV 보조 검출)
python3 -m logistics_vision.verify_camera_3d --model yolov8n.pt --fallback-hsv

# 3) GUI 없는 터미널 검증 (5프레임 중앙값 안정화 결과를 JSON으로 출력)
python3 -m logistics_vision.verify_camera_3d --headless --frames 5 --target ALL --fallback-hsv
```

### 실시간 창 단축키
- **마우스 좌클릭**: 클릭한 픽셀의 3D 좌표 `(X, Y, Z) m` 실시간 측정 (우클릭: 해제)
- **`s`**: 5프레임 중앙값 안정화 검출 실행 (ROS 2 `/vision/detect_object`와 동일 로직) → 터미널 JSON 출력
- **`c`**: 현재 측정된 3D 좌표(클릭 좌표 우선, 없으면 1순위 검출 물체)를 `calibration_points_recorded.csv`에 추가  
  → `dobot_x, dobot_y, dobot_z` (mm)만 채우면 바로 `logistics_orchestrator/tools/calibrate_tool.py`에 투입 가능!
- **`1` / `2` / `0`**: 목표 색상 필터 `RED` / `BLUE` / `ALL` 전환
- **`m`**: 검출 모드 순환 전환 (`hybrid` → `hsv` → `yolo`)
- **`d`**: Depth 컬러맵 나란히 보기 ON/OFF
- **`q` / `ESC`**: 종료

---

## 3. ROS 2 Humble 서비스 노드 실행 (`/vision/detect_object`)

```bash
cd ~/ros2_ws
colcon build --packages-select logistics_interfaces logistics_vision --symlink-install
source install/setup.bash

ros2 run logistics_vision vision_node --ros-args \
  -p model_path:=yolov8n.pt \
  -p enable_hsv_fallback:=true \
  -p stable_frames:=5
```

다른 터미널에서 서비스 호출 테스트:
```bash
ros2 service call /vision/detect_object logistics_interfaces/srv/DetectObject "{target_color: 'RED'}"
```

---

## 4. 단위 테스트 실행 (카메라 미연결 환경 가능)

```bash
cd logistics_vision
python3 -m pytest -p no:anyio -v
```
