# Waffle Pi 6호기 터미널 주행

## A로 수동 복귀 후 목표점 주행

PC에서 아래 명령을 각각 실행한다. ROS 환경은 자동 설정된다. 로봇 bringup과 PC Nav2는 켜 둔다.

- `~/goal36 check`는 이동 없이 A 정지 스캔, 현재 차체 위치, 저장 경로 3구간을 검사한다.
- `~/goal36 align-A`는 실제 A로 재배치한 경우에만 사용한다. 정지 스캔 3회가 A와 일치하면 필요시 AMCL을 보정한다. 이동하지 않는다.
- `~/goal36 run`은 실제 주행 명령이다. 모든 검사 통과 및 현장 여유 공간, 장착물, 비상정지 수단 확인 후에만 실행한다. A→1→2→B를 순서대로 검사하며 이동한다. 복귀는 시작하지 않는다. 다른 실행 명령과 병행하지 않는다. Ctrl+C는 취소를 요청한다. 정지가 확인되지 않으면 현장 비상정지를 사용한다.

이번 수동 복귀 후 지도 위치를 약 (0.471, 1.139, −0.063)으로 보정했다. A 우측 지도 장애물과 차체 영역이 겹쳐 출발 검사 실패. 시험 주행은 하지 않았다. 실제 우측 구조물과 지도 경계를 대조하고 유효성 실패가 해소되기 전에는 아래 과거 단계별 명령으로 우회하지 않는다.

과거 성공 기록은 위치 표본뿐이다. 명령은 이 표본과 경유점으로 계산한 outbound_trace/candidate.json을 사용한다. 실기 완주 미검증. 실행 검사를 통과하면 outbound_trace/runs/run_*.csv에 이번 위치를 별도 기록한다. 중도 정지 시 부분 기록도 남는다. 아래 이전 절차는 참고용이다.


기존 soarm_map.yaml과 Nav2가 가동 중인 PC용이다. 로봇 SSH bringup 창은 열어 둔다.
2026-12-22 16시 세션에서는 A에서 22cm 직진을 이미 마쳤다. 같은 장소에서 start를 반복하지 않는다.

## 이전 단계별 명령용 새 터미널

```bash
cd ~/ros2_ws/waffle_mapping/session_20261222_1015
source /opt/ros/humble/setup.bash
source ~/turtlebot3_ws/install/setup.bash
export ROS_DOMAIN_ID=36 ROS_LOCALHOST_ONLY=0 TURTLEBOT3_MODEL=waffle_pi
systemctl --user is-active soarm-nav36-session waffle36-position waffle36-track-log
cat live36.txt
```

서비스가 없거나 재부팅한 경우 HANDOFF.md 4~5절을 참고해 실제 위치를 확인하고 복원한다. 과거 초기 위치를 자동 적용하지 않는다.

## 도봇 A에서 SO-ARM B까지

한 번에 한 단계씩 실행한다. 각 단계에서 --execute 없이 점검하고, 문제가 없을 때만 같은 단계에 --execute를 붙인다. start의 기본 점검은 출발 자세만 확인한다. 직진은 Nav2 DriveOnHeading의 로컬 충돌 검사에 의존한다. 좌우와 뒤를 포함해 실제 작업 공간과 정지 수단을 확인한다.

| 단계 | 이동 없는 점검 | 실제 이동 |
|---|---|---|
| A에서만 22cm 출발 | `python3 outbound_nav36.py start` | `python3 outbound_nav36.py start --execute` |
| 1번 방향 좌회전 (회전 공간 확보 후) | `python3 outbound_nav36.py left` | `python3 outbound_nav36.py left --execute` |
| 출발 직진 후 1번 | `python3 outbound_nav36.py 1` | `python3 outbound_nav36.py 1 --execute` |
| 1번에서 2번 | `python3 outbound_nav36.py 2` | `python3 outbound_nav36.py 2 --execute` |
| 2번에서 B | `python3 outbound_nav36.py B` | `python3 outbound_nav36.py B --execute` |

16시 세션에서 22cm 출발 후 추가 20cm 직진 중 오른쪽 약 27° 편향이 발생했다. 이 추가 동작은 자동화하지 않았다. 기존 정지점에서는 좌회전 검사가 실패했다. 손으로 재배치했다면 실제 자세에 맞게 AMCL을 먼저 재설정한다. left는 지도와 라이다 위치, 회전 경로를 검사하고 --execute일 때만 Nav2 Spin을 호출한다.

1·2·B는 현재 위치에서 ComputePathToPose로 계획하고 IsPathValid가 통과한 경우에만 FollowPath로 이동한다. 이전 실험의 고정 후보를 재생하지 않는다. 오류나 통신 지연이 발생하면 다음 단계로 넘어가지 않는다. Ctrl+C는 진행 중인 목표 취소를 시도한다. 정지가 확인되지 않으면 현장 비상정지를 사용한다. 중복으로 목표를 보내지 않는다.

## B에서 복귀

B에서 작업이 끝나고 팔과 바구니가 분리됐으며 후진 공간이 확보됐을 때만 별도로 실행한다.

```bash
python3 return_nav36.py --execute-from B
```

B→2→1→정렬점→A 순이다. 전체 자동 복귀는 실기 검증 중이다. A 부근에서 멈추면 `python3 return_nav36.py`로 정지 위치만 확인한다. 자세 오차로 실패하면 임의로 B부터 재실행하지 않는다.

## 이전 중단 위치 (수동 복귀 전)

2026-12-22 16:53 KST 기준 `live36.txt`의 위치는 약 `(0.864, 1.084, -0.523 rad)`이다. A에서 첫 22cm 이동은 성공했다. 이후 추가 20cm 직진에서 로봇이 오른쪽으로 약 27° 틀어져 정지했다. 이 위치에서 1번 경유점 방향 좌회전 경로는 Nav2 유효성 검사에서 실패했다. 따라서 `left --execute`, `1 --execute`, `2 --execute`, `B --execute`는 현재 상태에서 실행하지 않는다.

`python3 outbound_nav36.py left`는 검사 전용이다. 다시 검사해 통과하는지, 현장에서 회전 공간이 있는지 확인한 뒤에만 실행 옵션을 고려한다. 검사가 실패하면 로봇을 더 움직이지 않는다. 사람이 밀거나 재배치했다면 현재 map 자세와 AMCL을 다시 맞춘다. 현재 지도 자세와 라이다 정합은 약 5cm 차이가 확인돼 재초기화 없는 강제 경로 실행을 금한다.

현재 확인된 실제 행동은 짧은 A 출발뿐이며 1, 2, B 도착은 검증되지 않았다. 복귀 명령도 B 도착 후 별도 점검을 거쳐 사용한다. 주행마다 CSV는 `outbound_trace/tracks/`에 저장된다.
