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

### 출발 앞차 추가 시험

기본 시연에는 고정 배치와 기존 교통 신호를 사용한다. 별도 시험에서만 `--departure-lead`로 출발 차로 약 21.4m 앞에 승용차를 배치했다. 실제 앞차와 버스가 함께 움직인 관측이 있었지만 버스는 첫 커브 38.57m에서 주행 가능 영역 경계 판정으로 120초 동안 정지했다. 당시 앞차는 이미 떠났다. 이 회차에서는 정차 중 최적화 재시도를 여러 콜백으로 나누는 옵션도 함께 시험했으므로, 두 변경 중 하나만을 정지의 원인으로 특정할 수 없다. 이 조합은 기본 시연에 채택하지 않았다. 실패 기록은 `log/optimizer-stop-recovery-20261130/split-qp-lead-seed20261124/`에 보존했다.

### 정차 직전 제동 충격의 비교 시험

완주 회차에서 −3m/s²보다 강한 감속 96프레임을 다시 확인했다. 96개 모두 해당 프레임 또는 직전 프레임에 브레이크 입력이 있었고, 60개는 직전 속도가 1m/s 미만이었다. 주차 브레이크는 모두 해제돼 있었다.

별도의 빈 Town05에서 같은 직선 구간·시간 간격·페달 입력으로 Fuso Rosa와 Model 3를 비교했다. 0.7m/s 이상까지 가속한 뒤 브레이크 0.0001을 줬을 때 Fuso Rosa는 50ms 동안 0.755→0.020m/s(−14.69m/s²), Model 3는 0.711→0.001m/s(−14.22m/s²)를 기록했다. 같은 조건에서 브레이크 0인 경우 4초 동안 가장 큰 감속은 각각 −0.43, −0.79m/s²였다. 이 실험은 주변 객체·신호나 Autoware 제동 명령 없이도 정차 직전의 충격을 재현했다. 노선의 각 정지 명령이 정당했는지는 별도로 판정해야 한다.

저속 페달 응답 표도 별도로 측정했다. 완주 실측의 안정된 가속 페달 구간 983개(서로 겹치는 0.5초 창)에서 가속도 평균 절대 오차는 기존 표 0.115m/s², 시험용 추정 0.170m/s²여서 교체를 보류했다. [차종별 제동 및 가속도 오차](pedal-comparison.json)

비교 측정은 다른 차량과 보행자가 없는 전용 Town05 서버에서 재현할 수 있다.

```bash
for vehicle in vehicle.mitsubishi.fusorosa vehicle.tesla.model3; do
  /home/a/CARLA/venv-0.9.16/bin/python tools/carla_bus_actuation_probe.py \
    --port 2100 --vehicle-blueprint "$vehicle" --speeds .7 1.39 2 \
    --acceleration-pedal .35 --brake-pedals 0 .0001 .005 .1 --throttle-pedals \
    --observation-s 4 --output "/tmp/stop-comparison-$vehicle.json"
done
```
