# `logistics_interfaces` (ROS 2 Humble 커스텀 인터페이스 패키지)

중앙 관제 서버(`logistics_orchestrator`)와 각 로봇 노드(`vision`, `dobot`, `conveyor`, `soarm`, `turtlebot`)가 공통으로 사용하는 Service/Action 정의 패키지입니다.

## 인터페이스 목록

| 유형 | 파일 | 기본 이름 | 용도 |
|---|---|---|---|
| Service | `srv/DetectObject.srv` | `/vision/detect_object` | Depth 카메라 색상·3D 좌표 감지 |
| Action | `action/DobotPickPlace.action` | `/dobot/pick_place` | Dobot 픽킹 및 컨베이어 시작점 적재 |
| Action | `action/RailTransfer.action` | `/rail/transfer` | 컨베이어 레일 종점 이송 |
| Action | `action/SoArmSort.action` | `/soarm/sort` | SO-ARM(ACT/Diffusion) 추론 트리거 및 분류·적재 |
| Action | `action/TurtleBotDeliver.action` | `/turtlebot/deliver` | TurtleBot3 지정 도착점 자율주행 복귀 |

> **공통 좌표 계약**: 모든 `geometry_msgs/PoseStamped`의 위치는 **meter(`m`)**, 회전은 **Quaternion(`rad`)**, `header.frame_id`를 명시합니다. Dobot의 `mm`/`deg` 등 장비 고유 단위 변환은 각 드라이버 노드에서 수행합니다.

## Ubuntu / ROS 2 Humble 빌드 방법

```bash
cd ~/ros2_ws
colcon build --packages-select logistics_interfaces
source install/setup.bash

# 빌드 결과 확인
ros2 interface list | grep logistics_interfaces
ros2 interface show logistics_interfaces/srv/DetectObject
ros2 interface show logistics_interfaces/action/SoArmSort
```
