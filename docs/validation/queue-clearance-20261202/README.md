# 사고 뒤 정체 차량 회피와 도심 재출발 시험

기준 소스는 `2602ec1`이다. 이 시험은 CARLA Town05와 Autoware의 GT 객체·신호 입력을 사용했다. 교통 시드는 20261124, 하차벨 시드는 197이다.

## 순환로 대기열

종전 서비스 운행의 정지 대상은 같은 높이의 1차로 Tesla였다. 객체가 148m 이상 앞에서 이미 인식됐지만 기존 도로 경계를 확장하는 단계는 원래 경계 안에 있는 정차 차량 주위에 공간을 남기지 못했다. 2차로를 달리던 버스가 이 차량에 0.33m까지 접근한 뒤 종방향 제동이 개입했다.

차체 높이와 겹치고 같은 방향으로 정렬된 인접 정차 차량의 외곽을 기존 객체 여유와 함께 주행 경계에 반영했다. 실제 충돌체, 종방향 제동, AEB, 신호와 양보 판정은 기존 설정을 사용한다. 별도 구간 시험에서는 일반 Traffic Manager 차량 2대의 출발 위치를 사고 상류로 옮겨 대기열을 재현했다. 사고차 두 대는 별도의 고정 액터이며 주행 차량 40대 집계에서 제외한다. 통합 운행은 원래의 교통 배치를 사용한다.

| 같은 구간 시험 | 기준 | 수정 후 |
|---|---:|---:|
| 주행 거리 | 229.84m | 590.88m |
| 정차 대기열과 최소 차체 간격 | 0.328m | 0.996m |
| 최근접 시 버스 속도 | 0.03km/h | 15.11km/h |
| 비상 진단 메시지 | 3 | 0 |
| 버스 충돌 | 0 | 0 |
| 결과 | 120초 무진행 | 회피 후 1차로 복귀 |

횡이동 중 실측 최저는 회피 19.54km/h, 복귀 17.25km/h였다. 대기열 옆 s=400~465m 전체의 최저는 5.56km/h였다. 경계 모듈 회귀 시험은 59개 통과, 기존 비활성 시험 1개였다. [측정](section-comparison.json)

```bash
scripts/carla/run_ring_incident "log/queue-section-$(date +%Y%m%d-%H%M%S)" --ring-incident-queue
```

## 통합 운행에서 발생한 도심 정지

추종 여유 0.13m 시험은 S03에서 2명이 탑승하고 5.15초 대기한 후 재출발했다. 차량 40대 환경에서 311.53m 이동 후 종료했다. road 0의 311.04m에서 적색에 정상 정지했으나 녹색에도 출발하지 못했다. 부분 도심 평균은 전체 2.10km/h, 이동 중 6.02km/h였다. 영상은 로컬 `log/queue-clearance-20261202-154312/full/drive.mp4`에 있다. [장면 시각](failed-city-events.json) · [지체 시간](failed-city-delay.json)

녹색인 ROS 652.07초에 후축 위치에서 평활 경로의 목표는 8.33m/s, 최종 궤적은 0m/s였다. 우측 차선 변경 후보는 대기 중이었으나 행동 계획 경로의 정지는 회전 후에 있었다. 실제 최적화기에 같은 입력을 격리 재생하자 고정된 현재 자세의 차체 여유 제약을 만족할 수 없어 최적화가 실패했다. 최종 경로의 최근접 자세는 약 0.176m 여유였고, 물리 후축 자세로 계산한 차체 여유는 0.067m였다. 실제 자세에 기존 0.12m 경계 여유를 적용하면 0.0685m²가 가상 주행 경계를 넘어간다. 차체 자체는 이 순간 경계 안에 있었다. [재생 입력](green-311.json.gz) · [최적화기 로그](green-311-optimizer.log) · [실측 자세의 차체 여유](311-footprint.json)

이전 완주 영상에서 차로 띠를 벗어났던 위치 중 10m 격자·높이별 대표점 83곳을 CARLA 정적 메시와 대조했다. 도로 69곳, 차선 도색 14곳이었다. 이 표본으로 모든 프레임의 차체 전체가 도로에 있었는지는 확정할 수 없다. [메시 표본](before-mesh.json)

## 실행과 복원

원본 라이브러리와 새 라이브러리는 `log/queue-clearance-20261202-154312/deploy/{original,candidate}/`에 보존했다. 이전 상태를 복원하려면 시험 종료 후 Autoware를 정지하고 원본 `libautoware_behavior_path_planner_common.so`를 컨테이너 `selfcar-carla-autoware`의 `/opt/carla_overlay/lib/`에 복사한다. 스택을 재시작하고 실제 로드된 라이브러리를 `tools/carla_loaded_planning_modules.py`로 대조하며 실행 중 추종 여유는 0.13m로 복원한다. 소스 기준은 `git worktree add --detach ../carla_pp-2602ec1 2602ec1`로 별도 확인할 수 있다. 순환로 수정 라이브러리 SHA-256은 `b04e4dfb9eb5c953cc8ab269784d11c19b682aa4d3833ced338ab9d1db7f82da`다.

기존 11월 5일 기록 `log/bus-full-lap-20261105/attempt-14/collision-observer.jsonl`은 해제 결과와 원본 바이트를 대조하고 같은 위치의 `.zst`에 무손실 보존했다. `zstd -d 파일명.jsonl.zst`로 복원할 수 있다.

```bash
/home/a/CARLA/venv-0.9.16/bin/python tools/record_bus_city_demo.py \
  "log/service-queue-$(date +%Y%m%d-%H%M%S)" --video --ring-collision-scene \
  --departure-queue-seconds 16 --city-through-traffic --smooth-npc-red-approaches --ring-speed-kmh 27
```

## 정지선 추종 비교와 승객 운행 한 바퀴

기준 도심 정지의 마지막 2m에서 계획과 실제 자세의 차이가 커졌다. 노선 308.16m의 실제 차체 여유는 0.258m, 계획 0.260m였다. 311.04m 정지 시점에는 실제 0.068m와 계획 0.175m였고 두 자세의 방향 차이는 약 0.74도였다. 0.13m와 0.19m 추종 여유를 각각 적용한 S04→S05 실차 시뮬레이션 구간 시험은 모두 약 168m를 통과했다. 그러나 0.19m를 전체에 적용하면 S01 출발점에서 최적화 해를 얻지 못했다. 실제 출발 입력의 독립 재생에서도 0.13m는 해를 얻었고 0.19m는 실패했다. 해당 후보는 폐기했다.

다음 후보는 추종 여유 0.13m, 의무 경계 여유 0.12m를 유지하고 직선의 선호 여유(`mpt.clearance.straight_soft_clearance_from_road`)를 0.10m에서 0.23m로 조정했다. 출발점 재생을 통과한 뒤 이전과 같은 차량 40대, 고정 사고차 2대, 횡단 보행자 5명으로 운행했다. 전체 기록 위치는 `log/queue-clearance-20261202-154312/full-soft/`이다.

- Autoware AUTO로 2,017.82m를 주행해 S01로 돌아왔다. 앞차에 4.45m 간격으로 멈춘 영상 시각은 00:28.7, 앞차를 따라 재출발한 시각은 00:38.9다. S03·S05·S06·S09 서비스 시간은 5.00·5.12·5.05·5.27초였다. 횡단보도 55에서 보행자는 08:33.8에 진입하고 08:46.7에 이탈했다. 버스는 08:52.6에 진입했다. 횡단 5건의 동시 점유는 0프레임이었다.
- 사고 회피 요청은 11:36.9, 첫 사고차 통과는 12:04.8, 1차로 복귀는 13:01.5다. 두 고정 차량의 변위는 각각 0m였다. 일반 정차 대기열과 가장 가까운 시점에 차체 간격 0.997m, 버스 속도 13.23km/h였다. 차선 변경 중 최저는 회피 19.72km/h, 복귀 18.64km/h였다. 고가 s=475~495m 구간 최저는 19.11km/h였다.
- 충돌·적색 진입·비상 진단은 0건이었다. 도심 전체 3.66km/h, 이동 중 6.60km/h, 빈 직선 0.50초 표본은 24.97km/h였다. 신호에 귀속된 정지는 376.13초였다. 1,737.58~1,760.00m 교차로 지체가 가장 컸다. 10km/h 미만이 110.28초, 이 중 신호 정지 요인이 72.12초였다.
- 급제동 기준 초과 4회는 모두 0.81km/h 이하에서 발생했다. ROS 가속도 명령과 물리 감속을 별도로 보존했다. 저크 초과는 77회였다. 롤링 신호·교통 배치 때문에 2·3차로 차량이 사고 장면 당시 약 400m 떨어져 있었다. 인접 차량 장면 검사에서 실패했으며, 이 운행은 전체 시연 합격 조건을 충족하지 못했다.

[측정](service-lap.json) · [영상 장면](service-video-events.json) · [속도와 정지 요인](service-delay.json) · [급제동 창별 제어·주변 차량](service-brakes.json)

이번 시험을 재현하려면 앞 절의 녹화 명령 전에 실행 중인 노드에서 두 값을 적용한다. 시험 종료 후 원래 운용 값은 각각 0.13과 0.10이다.

```bash
docker exec selfcar-carla-autoware bash -lc '
  source /opt/ros/jazzy/setup.bash
  node=/planning/scenario_planning/lane_driving/motion_planning/path_optimizer
  ros2 param set "$node" mpt.clearance.tracking_clearance_from_road 0.13
  ros2 param set "$node" mpt.clearance.straight_soft_clearance_from_road 0.23'
```

저장 공간 확보 과정에서 11월 5일 `log/bus-full-lap-20261105/`의 `attempt14-entry-context.json`, `attempt13-stop-context.json`, `attempt11-230-context.json`도 원본과 해제 내용을 대조해 같은 위치에 .zst로 보존했다. 시험 원본 영상·MCAP·서비스 기록은 각 실행 디렉터리에 있다.
