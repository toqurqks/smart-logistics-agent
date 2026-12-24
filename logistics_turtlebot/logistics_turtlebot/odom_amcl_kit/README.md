# 다른 조용 · Odometry + AMCL 실습 키트

**처음에는 `bash run.sh plan outbound`로 구조부터 확인하세요.** 다음은 [COMMANDS.md](COMMANDS.md)의 터미널별 명령을 따라가면 됩니다. 예제는 6호기 동선을 설명하기 위한 값입니다. 다른 조의 실제 지도와 좌표를 넣기 전까지 step은 잠겨 있습니다.

## 내 조 환경으로 바꾸기

1. maps 폴더에 직접 만든 지도 YAML과 PGM을 복사합니다. 예를 들어 maps/lab.yaml의 image가 lab.pgm이면 같은 폴더에 lab.pgm을 둡니다.
2. settings.yaml의 domain을 조별 숫자로, map을 maps/lab.yaml로 설정합니다. model과 lds도 확인합니다. example_only는 우선 true로 둡니다.
3. COMMANDS.md의 bringup, localize, rviz를 켭니다. 초기 자세를 잡고 실제 좌표와 지도, 라이다 윤곽을 대조합니다. 예제 경로는 다른 장소의 좌표입니다.
4. 각 지점에서 로봇이 정지하고 위치가 맞을 때 `bash run.sh check`의 pose를 기록합니다. 지도 원점과 축이 같은 환경에서만 이 좌표를 재사용하세요.
5. routes.yaml에서 예제 전체를 아래와 같은 구조로 교체합니다. 실제 측정값을 사용하고 불필요한 임무는 삭제합니다. 경로를 바꾼 뒤 RViz 표시도 다시 시작합니다.

```yaml
missions:
  outbound:
    - {name: A, pose: [0.0, 0.0, 0.0]}
    - {name: P1, pose: [0.5, 0.0, 0.0], reverse: false}
    - {name: B, pose: [1.0, 0.0, 0.0], reverse: false}
  return:
    - {name: B, pose: [1.0, 0.0, 0.0]}
    - {name: P1, pose: [0.5, 0.0, 0.0], reverse: true}
    - {name: A, pose: [0.0, 0.0, 0.0], reverse: true}
```

pose 순서는 x(m), y(m), yaw(rad)입니다. 양의 회전은 반시계 방향입니다. reverse는 **해당 지점으로 들어가는 구간**에 적용합니다. 후진 구간은 차체 앞이 이동 방향과 반대입니다. 회전이 필요하면 회전 가능한 공간에 지점을 추가하세요.

6. 각 경로의 plan과 test_offline.py를 확인합니다. 별도 조의 도메인과 지도, 경로를 확인한 뒤 settings.yaml의 example_only를 false로 바꿉니다. 먼저 실행 옵션 없이 step을 조회합니다.

## 구성

- run.sh와 mission.py가 명령 선택, 환경 설정, 경로 계산을 담당합니다.
- runtime.py는 /odom 변화량으로 짧은 직진·후진·회전을 제어합니다. /scan은 수신 시각을 확인합니다. 장애물 회피는 구현하지 않았습니다.
- localization.yaml은 지도 서버와 AMCL 설정입니다. 새 환경에서는 프레임, 센서, 위치 추정 파라미터를 검토하세요.
- route.rviz와 display.py는 경로와 현재 차체를 표시합니다. 차체 사각형은 Waffle Pi의 예시 크기이며 장착물은 반영하지 않습니다.

이 키트는 수동으로 확인하던 구간 제어를 재구성한 예제입니다. 새 명령으로 실기 왕복을 검증하지 않았습니다.
