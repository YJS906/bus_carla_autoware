# Town05 도심·순환로 1바퀴 주행 기록

2026년 11월 30일 Fuso Rosa 버스가 승객 서비스와 함께 2.011km를 완주했다. 출발부터 종점까지 약 23분 24초가 걸렸다. 일반 신호를 사용했고 버스는 Autoware가 운전했다. 차량·보행자·신호·위치는 GT 입력을 사용했다.

[실제 위치 기록으로 한 바퀴 재생](one-lap-map.html) · [수치와 진단 시각](one-service-lap.json) · [시험 전 정한 판정 기준](acceptance.json)

| 항목 | 측정 결과 |
|---|---|
| 주변 교통 | 시내 30대·순환로 진행 방향 10대 배치. 관측 최소 40대 |
| 승객 서비스 | S03 하차벨·대기 승객 2명, S05 하차벨, S06 대기 승객 1명, S09 대기 승객 2명. 정차 5.00~5.05초, 네 번 자동 재출발 |
| 보행자 | 세 횡단보도의 5명이 반대편 인도까지 이동 |
| 안전 기록 | 버스·주변 차량·보행자 충돌 0, 신호선 진입 녹색 13회·황색 1회, 적색 위반 0 |
| 속도 | 시내 정차 포함 3.64km/h·이동 중 5.92km/h, 순환로 평균 12.02km/h, 전체 최고 29.78km/h |
| 승차감 | 연속 50ms 프레임 28,086개 관측. −3m/s² 미만 96프레임, 최저 −18.78m/s². 비상 상태 메시지 8개 |
| 차체 | 정적 도로 표면 위 1m 이동 간격으로 1,864개 자세를 조사했다. 차체 외곽 표본 55,920곳은 도로와 도색선 위였다. 표본 사이의 연속 경계, 횡단 중 양보, 비상 진단의 개별 원인은 추가 검토 대상이다. |

시내 속도와 승차감은 목표에 미달했다. 순환로의 원시 차로 투영에서 두 차례 배정과 다른 도로·방향이 관측됐다. 이 주행에서는 버스가 움직이면서 앞차를 지속적으로 추종한 증거도 부족하다.

### 기준점 복원과 실행

로컬 이미지 `selfcar-2026-carla:town05-city40-one-lap-20261130`의 ID는 `sha256:1a52b46a680857dab95d9cdec8068b032523b82584173c003804eb9daab976db`이다. 차량과 소스의 기존 설정은 Git 커밋 `2476517`에 대응한다. 실행한 최적화 설정 사본은 [one-service-lap-optimizer.yaml](one-service-lap-optimizer.yaml)에 있다. 복원 시 같은 Town05Bus 맵과 기존 Fuso Rosa 물리 모델을 사용한다.

기존 시험이 종료된 깨끗한 Town05 환경에서 다음 명령으로 실행한다. 이 기록의 교통 시드는 20261124, 하차벨 시드는 197이다.

```bash
cd /home/a/carla_pp
CARLA_AUTOWARE_IMAGE=selfcar-2026-carla:town05-city40-one-lap-20261130 scripts/carla/carla_autoware start-bus
scripts/carla/run_bus_city_demo "log/city40-lap-$(date +%Y%m%d-%H%M%S)" --headless
```

원본 서비스 기록·정지 스냅샷은 `log/optimizer-stop-recovery-20261130/retry-qp-seed20261124/`, 물리 프레임은 같은 상위 디렉터리의 `retry-native.jsonl`에 있다. 당시 ROS bag은 `selfcar-carla-autoware:/tmp/retry-demo-bag`에 보관했다.
