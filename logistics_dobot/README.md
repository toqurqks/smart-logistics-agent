# `logistics_dobot` — Dobot Magician ROS 2 Humble Action Server

USB Serial 기반 Dobot Magician을 ROS 2 Action/Topic/Service로 노출하는 패키지입니다.

## 인터페이스
| 유형 | 이름 | 타입 | 설명 |
|---|---|---|---|
| Action | `/dobot/pick_place` | `logistics_interfaces/action/DobotPickPlace` | 선상승(`MoveL`) → 상공(`MoveJ`) → Z축 파지(`MoveL`) → 컨베이어 적재 |
| Topic | `/dobot/pose` | `geometry_msgs/msg/PoseStamped` | 현재 흡착컵 끝단 좌표 (`dobot_base_frame`, meter) |
| Service | `/dobot/home` | `std_srvs/srv/Trigger` | 원점 복귀 |
| Service | `/dobot/suction` | `std_srvs/srv/SetBool` | 흡착컵/그리퍼 ON/OFF |
| Service | `/dobot/emergency_stop` | `std_srvs/srv/Trigger` | 즉시 정지 및 큐 초기화 |

## 실행 방법
```bash
# 실기기 연결 실행
ros2 run logistics_dobot dobot_action_server --ros-args \
  -p port:=/dev/ttyACM0 \
  -p velocity_ratio:=40.0 \
  -p approach_height_mm:=85.0

# 하드웨어 없이 통신 테스트 (Mock)
ros2 run logistics_dobot dobot_action_server --ros-args -p mock_mode:=true
```
