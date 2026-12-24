# ROS 2 Humble · 오도메트리 주행과 AMCL 위치 추정

Ubuntu 22.04, ROS 2 Humble, TurtleBot3 Waffle Pi, 기본 네임스페이스를 기준으로 만들었다. PC에 압축을 풀고 run.sh가 있는 폴더에서 터미널을 연다. 예제 경로는 다른 실험실에서 그대로 쓰지 않는다.

## 1. 로봇 없이 경로 확인

```bash
bash run.sh help
bash run.sh plan outbound
bash run.sh plan return
bash run.sh plan via1
/usr/bin/python3 -B test_offline.py
```

plan은 직선 구간과 순서를 JSON으로 출력한다. test_offline은 구간 방향, 거리, 범위 검사를 확인한다. 두 명령 모두 지도 장애물, 바퀴 미끄러짐, 실제 도착을 검증하지 않는다.

## 2. 준비

- PC에는 ROS 2 Humble의 rviz2, nav2_bringup, nav2_amcl, nav2_map_server, tf2_ros, rclpy, 메시지 패키지와 python3-yaml이 필요하다. 6호기 원본 분석에는 python3-numpy, python3-scipy, python3-pil도 필요하다.
- 필요 시 PC에서 아래 명령으로 설치한다. ROS 2 apt 저장소가 설정된 환경을 전제로 한다.
```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-rviz2 python3-yaml python3-numpy python3-scipy python3-pil
```
- settings.yaml에서 domain은 조별로 배정된 숫자를 쓴다. 같은 조 PC와 로봇만 같은 값으로 설정한다. 다른 조의 토픽이 섞이지 않도록 한다. map은 이 폴더 기준 지도 YAML 경로다. 지도 YAML의 image도 실제 PGM 파일을 가리켜야 한다.
- 각 터미널에서 run.sh가 Humble과 설치된 ~/turtlebot3_ws 환경을 불러온다. 다른 작업공간은 run.sh에서 수정한다. PC와 로봇 시계가 동기화되어 있어야 한다.
- 기본 입력은 /scan, /odom, /tf, /tf_static이고 속도 명령은 /cmd_vel의 geometry_msgs/msg/Twist다. TF는 map → odom → base_footprint, 라이다까지 연결되어야 한다. 다른 모델, 프레임, 네임스페이스, TwistStamped는 별도 수정이 필요하다.

## 3. 로봇과 PC에서 실행

이미 실행 중인 구성 요소는 중복으로 켜지 않는다. 로봇에는 TurtleBot3 드라이버가 설치되어 있어야 한다.

**로봇 터미널**에서 폴더와 설정 파일을 복사했다면 아래 명령을 쓴다.

```bash
bash run.sh bringup
```

폴더를 PC에만 뒀다면 로봇 SSH 터미널에서 직접 아래 명령을 사용한다. 숫자와 모델은 실제 장비에 맞게 변경한다.

```bash
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
read -rp '배정된 ROS_DOMAIN_ID 숫자 입력 > ' ROS_DOMAIN_ID
export ROS_DOMAIN_ID ROS_LOCALHOST_ONLY=0
export TURTLEBOT3_MODEL=waffle_pi LDS_MODEL=LDS-03
ros2 launch turtlebot3_bringup robot.launch.py
```

**PC 터미널 1**에서 지도 서버와 AMCL을 켠다. 전체 Nav2 주행 스택이나 다른 속도 제어기를 동시에 실행하지 않는다.

```bash
bash run.sh localize
```

**PC 터미널 2**에서 경로 하나를 선택한다. 복귀 시 기존 표시 창을 닫은 후 return으로 바꾼다.

```bash
bash run.sh rviz outbound
# 복귀 화면을 볼 때
# bash run.sh rviz return
```

**RViz 무동작 예상 주행 미리보기** (`/cmd_vel` 미발행, 현재 열려 있는 RViz 창에 차체 폭 통로·전/후진 화살표·가상 터틀봇 애니메이션 표시):

```bash
bash run.sh preview return
bash run.sh preview outbound
# 현재 AMCL 위치에서 시작하거나 배속 조정
# bash run.sh preview return --from-current --speed 1.5
```

RViz의 2D Pose Estimate로 실제 위치를 클릭하고 앞 방향으로 드래그한다. Scan이 지도 벽과 맞고 차체 방향이 맞는지 확인한다. 이전 주행의 초기 위치는 자동 적용하지 않는다. 경로가 화면 밖이면 휠과 마우스로 확대·이동한다.

**PC 터미널 3**에서 정지 상태의 위치와 다음 동작을 조회한다.

```bash
bash run.sh check
bash run.sh step outbound 1
# B에서 복귀를 점검할 때
# bash run.sh step return 1
```

check가 반환하는 pose는 지도 기준 [x, y, yaw_rad]다. cmd_publishers가 0이고 cmd_subscribers가 1인지 확인한다. scan_age와 odom_age는 초 단위다. check 자체로 위치 정합이나 장애물 여유가 보장되지 않는다.

## 4. 실기 동작은 한 번씩

**아래 명령은 바퀴를 실제로 구동한다.** 지정된 로봇과 현장 통제, 진행·후진·회전 공간, 장착물과 비상정지 수단을 먼저 확인한다. 이 방식에 장애물 자동 회피나 라이다 기반 충돌 정지 기능은 없다. 사람이 지켜보는 상태에서 사용한다.

```bash
bash run.sh step outbound 1 --execute
```

index는 plan에 나온 목표 지점 번호다. 1은 첫 목표 지점이다. 호출 한 번은 최대 14cm 전후진 또는 0.35rad 회전 중 하나다. 매번 정지하고 현재 위치를 확인한다. 같은 목표로 계속 갈 때에도 step을 실행 옵션 없이 먼저 조회한다. 위치 오차 3.5cm 이내에서는 position_in_tolerance를 반환한다. 자세와 작업 가능 여부는 별도로 확인한다. 다음 지점 번호는 직접 선택한다. 복귀는 별도 명령이며 자동으로 연결되지 않는다.

- manual_alignment는 출발 자세나 근거리 방향을 직접 점검할 상태다. 자동 반복하지 않는다.
- 제어기는 구간 시작 시 지도 위치로 방향과 거리를 계산하고 이후 오도메트리 변화량으로 한 동작을 제어한다. 현재 버전은 최대 선속도 0.023m/s, 회전 속도 0.16rad/s다. yaw_rad는 계획 자세를 기록하며 종점 방향을 자동으로 맞추지 않는다.
- Ctrl+C는 정지를 요청한다. 실제 정지를 확인한다. 통신이 끊기거나 명령이 먹지 않으면 현장 비상정지를 사용한다. 오류 후에는 재시도 전에 실제 위치, 지도 정합, 다른 제어기와 통신 상태를 확인한다.
- 주행 표본은 logs/step_*.csv에 남는다. ROS 환경 변수는 run.sh가 실행하는 프로세스에만 설정된다.

### 자동 보정·재계획 도착 모드 (`step --replan`, `goto`, `run`)

이동 중 위치 틀어짐(`heading`), 회전 밀림(`rotation drift`), AMCL↔Odom 불일치(`localization disagreement`)가 감지되면 즉시 정지한 뒤 **정지 상태의 최신 AMCL 현재 위치로 기준을 보정하고 현재 위치에서 원래 목적지까지 경로를 다시 계산**해 이어서 이동한다.

```bash
# 1) 현재 위치 기준 1스텝 재계획 점검 / 실행
bash run.sh step outbound 1 --replan
bash run.sh step outbound 1 --replan --execute

# 2) 목적지 index 도착까지 자동 보정·재계획 주행 (권장: --align-yaw로 최종 각도까지 정렬)
bash run.sh goto outbound 1 --align-yaw
bash run.sh goto outbound 1 --execute --align-yaw

# 3) 미션 전체 경유점 순차 완주
bash run.sh run outbound --execute --align-yaw
bash run.sh run return --execute --from-index 1 --align-yaw
```

안전 제한(무한 루프·충돌 방지):
- `--max-corridor 0.45`: 원래 선분 대비 수직 이탈 `45 cm`까지는 현재 위치에서 재계획하고, 초과 시 `outside segment`로 차단한다.
- `--max-replans 6`: 한 구간에서 연속 재계획이 `6회`를 넘기면 정지한다.
- 연속 3회 직진/후진에서 목표 거리가 `5 mm` 이상 줄지 않으면 `no_progress`로 정지한다.
- 통신 끊김(`stale data`, `TF stale`), `/cmd_vel` 중복 제어(`graph changed`), `timeout`, `Ctrl+C`는 복구 불가 오류로 즉시 중단한다.

## 5. 연결 진단

별도 PC 터미널에서 실행한다. 위치가 튀면 실제 자세를 대조하고 정지 상태에서 RViz의 2D Pose Estimate로 재설정한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID="$(/usr/bin/python3 -c 'import yaml;print(yaml.safe_load(open("settings.yaml"))["domain"])')"
export ROS_LOCALHOST_ONLY=0
ros2 node list --no-daemon --spin-time 2
ros2 topic info /cmd_vel -v --no-daemon --spin-time 2
ros2 topic hz /scan
# Ctrl+C 후 이어서 확인
ros2 topic hz /odom
# Ctrl+C 후 이어서 확인
ros2 run tf2_ros tf2_echo map base_footprint
```

## 제어기 모의 시험

ROS 2 Humble이 설치된 PC에서 아래 명령은 실제 로봇과 통신하지 않고 전진, 후진, 양방향 회전과 종료 시 0 속도를 확인합니다.

```bash
source /opt/ros/humble/setup.bash
/usr/bin/python3 -Bs test_controller.py
```
