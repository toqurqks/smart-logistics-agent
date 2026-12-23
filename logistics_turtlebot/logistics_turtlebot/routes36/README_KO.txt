터틀봇 6호기 경로 자료 · 2026-12-22
목표점 A → 1 → 2 → B   soarm_outbound.yaml / outbound_nav36.py
복귀 B → 2 → 1 → A   soarm_return.yaml / return_nav36.py
복귀 시 1번 다음에 정렬점과 후진 도킹 단계가 추가됩니다.
왕복 지점 목록   soarm_round_trip.yaml
좌표는 soarm_map 기준이며 거리 단위는 m, yaw_rad는 라디안입니다.
두 실행 스크립트는 코드를 공유합니다. 압축 해제 시 폴더 구조를 유지하세요.
기존 PC의 ~/goal36은 원래 작업 폴더를 사용합니다. ROS 2 Humble 및 실행 중인 Nav2가 필요합니다.
문서의 위치와 실행 상태는 과거 기록입니다. 이번 자료는 실행 승인을 의미하지 않습니다.
이전에 B까지 구간별로 도착했고 복귀는 A 직전에서 중단됐습니다. 자동 왕복 완주는 검증되지 않았습니다.
outbound_trace/history.csv는 과거 도착 시도 중 일부 위치 표본이며 candidate.json은 재계산한 후보입니다.
tracks 폴더는 이후 세션에서 저장한 실측 기록입니다. 정지, 수동 재배치, 위치 추정 오류가 포함될 수 있습니다.
