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
