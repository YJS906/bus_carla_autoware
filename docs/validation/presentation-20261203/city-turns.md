# Town05 S01–S06 회전·서비스 재검증

CARLA와 Autoware를 연결해 물리 차체, GT 객체와 GT 신호로 운행했다. 교통 시드는 20261124, 하차벨 시드는 193이다. 같은 시드에서도 시뮬레이터와 ROS의 비동기 처리, 보행자 도착과 신호 도착 위상이 달라질 수 있다. 변화량은 각 설정의 1회 실측이다.

## 최종 판정

[최종 영상 8분 51초](drive.mp4) · [장면 시각](video-events.json) · [실행 결과](run-result.log)

S01 출발부터 S06 승객 서비스까지 버튼 입력 한 번으로 완료했다. 고정 사고차 두 대 외에 주행 차량 최소 40대를 확인했다. 다섯 신호 회전 구간에서 회전 도중 다시 정차한 사건은 0건이었다. 첫 비신호 우회전에서는 앞차가 출구를 막아 한 번 연속 대기했다. 버스·주변 차량 충돌 및 적색 진입은 0건이다. 도심 전체 평균 10km/h와 불필요한 급제동 해소는 미달이다. 영상 네 장면을 디코딩해 확인했다. 영상은 960×540, 초당 10프레임이다.

### 남은 제동의 최초 발생 지점

| 영상·진행거리 | 관측과 판정 |
|---|---|
| 03:44.2 · 278m | 무단횡단자 945가 버스 진로에 들어왔다. 진입 당시 버스 17.60km/h, 차체와 사람 간 최저 거리 2.49m, 0.05초 창 최저 종가속도 −6.77m/s². 실제 위험 대응 후 03:49.5 재출발했다. |
| 04:34.5 · 403m | 행동 계획은 진행 속도를 유지했다. 경로 최적화기의 검증된 경계 정지점이 전방 5.0m에서 1.2m까지 가까워지면서 목표 속도가 먼저 0이 됐다. 속도 평활기, 제어 명령, 제어기 비상 진단이 뒤따랐다. 실제 차량 충돌 위험을 입증한 사건으로 집계하지 않았다. |
| 04:44.0 · 416m | 최적화 경로는 진행 속도를 유지했다. ROS 289.517초 동적 장애물 모듈이 차량 UUID 22d25f1f55e654e48394aa04f87152aa에 대해 거리 약 0m 정지점을 발행했다. 코드에서 collision_to_ego는 충돌점에서 버스까지의 부호 거리다. −7.13m는 진행 방향 앞의 충돌 후보를 뜻한다. selected_stop_xy=none은 여유를 뺀 목표점 계산 실패를 뜻하며, 모듈은 현재 위치로 투영한 대체 정지점을 발행한다. 같은 시각 횡단보도 정지점도 전방 약 6m에 있었다. 직전 계획을 따른 네 예측 분기에서 같은 시각 차체 간격 최저는 4.10m였다. 이 계산에는 기존 감속 계획이 포함되므로 계속 주행해도 안전했다는 판정에는 쓸 수 없다. |
| 06:14.6 · 888m | 차선 변경 중 궤적 발행 상태 경고와 비상 명령을 확인했다. 경고 전 최종 궤적 수신 간격은 최대 0.417초, 최적화기 출력 간격은 0.400초였다. 평활기 속도 계획이 유지되는 동안 제어 명령이 0이 됐다. 발행 지연의 시스템 원인은 미확정이다. |

직전 통합 시험 film에서는 1,389m에서 같은 높이의 2차로 차량에 교차로 모듈이 반응했다. 최종 배치는 시험 시작 전 순환로 차량 한 대를 같은 차로에서 40m 뒤로 옮겼다. 최종 주행에서는 이 사건이 재발하지 않았고 실제 2차로 후방 차량과 3차로 주행 차량을 확인했다. 이 결과의 적용 범위는 해당 고정 시나리오다. 950–968m에서 감속 모듈의 대상 UUID 세 개를 별도 ROS bag으로 추적했다. 87개 표본 모두 객체 기준점과 버스 높이 차가 0.75m 이내였다. 두 UUID는 순환로 차량 874·876과 일치했고 나머지 하나는 주변 주행 차량 ID로 식별되지 않았다. 이 최종 주행에서 하부 도로 차량이 감속 대상이었다는 근거는 없다.

원본은 최종 폴더의 emergency-stages.jsonl, 416-predictions.json, 416-gaps.json, slowdown-bag, slowdown-objects.json, adjacent-traffic.json, actual-modules.json에 있다. 다음 재현은 아래 발표 실행 명령으로 같은 시드를 시작한다. 403m의 경계 정지점을 먼저, 416m의 원래 감속 전 경로와 상대 예측을 다음으로 비교한다. 경로 폭·차체 및 안전 여유를 보존한 대체 궤적과 진입 전 실제 제동 가능 거리가 다음 수정의 검증 대상이다.

## 변경과 비교 방법

- 저속 1.2m/s²·30도/s 설정과 1.5m/s²·45도/s 후보를 같은 서비스 경로에서 비교했다. 표의 이동 평균은 기존 서비스 분석기의 이동 판정을 적용했다. 전체 평균에는 승객 서비스·신호·교통 대기가 모두 포함된다.
- 동적 장애물의 각 예측 선분에 시간이 남도록 수정했다. 버스의 최대 가속에 따른 도달 범위와 제동 여유 밖에서 이미 끝나는 선분은 즉시 정지 후보에서 제외한다. 예측이 잘리거나 끝 위치가 점유된 경우는 기존 공간 검사를 적용한다.
- 정지해 있는 두 차량에 대해서는 신선한 연속 추적과 모든 예측 분기, 전·후방을 포함한 버스의 남은 전 차체 경로, 기존 안전 여유로 이격을 확인한 경우에만 남아 있는 정지 유지 시간을 해제한다. 녹화된 36m·423m에서는 이격이 확인됐고 94m와 260m에서는 해제 조건이 성립하지 않았다.
- 기존 앞차가 갈림길 초입에서 직진 연결로 552를 선택해 버스의 진행 방향을 벗어났다. 발표 시험에서는 같은 위치에서 동시에 출발한 이 차량이 S03까지 기존 노선의 연결 차로 ID를 따르도록 했다. CARLA 지도에서 499→8→157→5 순서를 재현했다. 신호·안전 검사와 나머지 차량 배치를 유지했다.
- S04 직후 road 1의 기준 신호 정차 시 차로 3.50m, 뒷축 오른쪽 편차 0.601m, 차체 중심 0.456m였다. 이동 중 지도 중심 대비 계획 입력은 0.0003m, 최적화 경로는 0.595m였다. 왼쪽 차체와 차로 반폭의 차이 0.343m, 경계 여유 0.12m와 추종 여유 0.13m를 합하면 0.593m다. 대기 중간 같은 차로 차량은 뒷축 기준 11.46m 뒤에 있었다. 정확히 중앙에 세우기 위해 차체를 축소하지 않았다.
- 기준 1413~1415m에서는 목표 속도 0이 먼저 전파됐다. ROS 2336.75초에 경로 형상 변경 재계획, 2336.77초에 종방향 비상제동 로그가 나타났다. 해당 시간창에서 근거리 동적 장애물 정지점은 발견되지 않았다. road 2084의 차선 경계 횡단은 기준 약 1437m였다.
- 평가 전 기준은 0.05초 창에서 종가속도 −3m/s² 미만, 0.25초 창에서 저크 −3.1m/s³ 미만 또는 +2.2m/s³ 초과다. 설명되지 않은 5초 초과 정지는 별도로 검토하며 더 짧은 멈칫거림도 표에 포함한다. 도로면 검사는 차체 외곽과 중심을 이용한 표본 조사다.

## 통합 주행 실측

| 주행 | 도심 전체 / 이동 km/h | 이동 차량 최저 | 충돌 버스 / NPC | 적색 진입 | 비상 진단 메시지 | 급감속 / 저크 구간 |
|---|---:|---:|---:|---:|---:|---:|
| 기준 | 5.12 / 9.75 | 40 | 0 / 0 | 0 | 8 | 10 / 50 |
| 속도 후보 | 5.12 / 10.10 | 40 | 0 / 0 | 0 | 8 | 10 / 53 |
| 시간 예측 수정 | 5.11 / 10.11 | 40 | 0 / 0 | 0 | 9 | 9 / 53 |
| 앞차 경로 수정 | 5.14 / 10.53 | 40 | 0 / 0 | 0 | 4 | 6 / 66 |
| 7번 접근 재현 | 5.15 / 10.62 | 40 | 0 / 0 | 0 | 5 | 4 / 64 |
| 최종 시연 | 6.91 / 11.39 | 40 | 0 / 0 | 0 | 8 | 7 / 44 |

## 교차로별 비교

각 셀은 평균 km/h / 정차 초다. 구간 안에서 0.1m/s 미만을 정차로 집계한다. 가까운 정지선 하나가 모든 회전 정지의 원인이라고 가정하지 않았다.

| 노선 거리와 회전 | 기준 | 속도 후보 | 시간 예측 수정 | 앞차 경로 수정 | 7번 접근 재현 | 최종 시연 |
|---|---:|---:|---:|---:|---:|---:|
| 30–56m right | 6.03 / 5.1 | 6.51 / 5.2 | 6.50 / 5.3 | 2.91 / 16.7 | 2.84 / 15.6 | 2.91 / 22.1 |
| 82–103m right | 5.06 / 3.6 | 4.70 / 4.0 | 4.81 / 3.9 | 10.43 / 0.0 | 10.76 / 0.0 | 11.31 / 0.0 |
| 162–194m left | 5.36 / 7.4 | 14.29 / 0.0 | 5.71 / 7.3 | 15.17 / 0.0 | 14.72 / 0.0 | 15.05 / 0.0 |
| 239–271m through | 4.56 / 9.3 | 5.22 / 6.1 | 5.50 / 5.9 | 17.78 / 0.0 | 12.04 / 0.0 | 4.68 / 11.3 |
| 318–348m left | 9.49 / 0.0 | 14.77 / 0.0 | 6.10 / 5.7 | 13.93 / 0.0 | 14.29 / 0.0 | 14.31 / 0.0 |
| 406–439m through | 4.66 / 7.2 | 7.95 / 0.7 | 7.63 / 2.7 | 7.48 / 2.5 | 7.22 / 2.5 | 7.14 / 4.8 |
| 468–500m through | 15.99 / 0.0 | 14.91 / 0.0 | 13.75 / 0.0 | 15.20 / 0.0 | 13.57 / 0.0 | 13.51 / 0.0 |
| 509–548m left | 13.79 / 0.0 | 15.87 / 0.0 | 15.64 / 0.0 | 15.69 / 0.0 | 15.71 / 0.0 | 16.76 / 0.0 |
| 1375–1415m left | 12.98 / 0.0 | 15.61 / 0.0 | 15.40 / 0.0 | 11.50 / 0.7 | 16.14 / 0.0 | 16.13 / 0.0 |
| 1431–1462m through | 10.60 / 0.0 | 11.15 / 0.0 | 13.29 / 0.0 | 12.14 / 0.0 | 12.90 / 0.0 | 13.25 / 0.0 |
| 1483–1518m through | 16.62 / 0.0 | 16.73 / 0.0 | 16.90 / 0.0 | 16.67 / 0.0 | 16.65 / 0.0 | 16.49 / 0.0 |

기준 주행의 첫 코너에는 연결된 정지선 통과 기록이 없다. 36m에서 Audi가 진행 도로에 진입했고 약 2.7m까지 접근했다. 평행한 단순 대향 통행으로 분류할 수 없다. 같은 Audi가 94m에서 다시 후방 정지 요인이 됐다. 179m에서는 경계 확인, 252m에서는 횡단보도, 260m에서는 이동 차량과 경계 검사, 279m에서는 실제 무단횡단 보행자, 423m에서는 동적 차량과 경계 확인이 기록됐다. 신호선 통과 9건에서 CARLA와 같은 ID의 ROS 신호는 모두 녹색이었다. 실제 배포 신호 모듈과 같은 바이너리로 신호 회귀 41건을 실행했다.

## 발표 실행 및 기록

현재 CARLA·Autoware 런타임에서 아래 명령을 실행하고, 하차벨 창이 출발 대기를 표시하면 **시험 운행 출발**을 한 번 누른다. 새 출력 경로를 사용한다.

```bash
cd /home/a/carla_pp
/home/a/CARLA/venv-0.9.16/bin/python tools/record_bus_city_demo.py "log/show-$(date +%Y%m%d-%H%M%S)" --finish-at-s06 --button-start --video
```

- 기준 결과물은 `log/turn10-20261203-175156/fixed`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.
- 속도 후보 결과물은 `log/s06-turn-audit-20261203-193844/candidate`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.
- 시간 예측 수정 결과물은 `log/s06-turn-audit-20261203-193844/final`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.
- 앞차 경로 수정 결과물은 `log/s06-turn-audit-20261203-193844/presentation`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.
- 7번 접근 재현 결과물은 `log/s06-turn-audit-20261203-193844/marked`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.
- 최종 시연 결과물은 `log/s06-turn-audit-20261203-193844/podium`에 있다. 영상은 `drive.mp4`, 장면 시각은 `video-events.json`, 구간별 정지 원인은 `junctions.json`을 사용한다.

기준 HEAD와 final_middle은 모두 fd74360d6628dc166e7e071c0749b49c89d3f754이다. 작업 전 Git·런타임과 개발 기록은 `log/s06-turn-audit-20261203-193844`에 있다. 자율주행 버스의 실도로 센서 인식이나 상용 운행에 대한 검증은 포함되지 않는다.

## 최종 영상에서 확인한 장면

| 장면 | 영상 시각 | 실측 |
|---|---|---|
| 시험 운행 출발 | 00:24.4 | 출발 대기 화면 departure-panel.png, 버튼 입력 1회 |
| S03 승객 서비스 | 02:32.3 | 3명 승차, 5.03초 대기 |
| S06 승객 서비스 | 08:47.6 | 1명 승차, 5.05초 대기 |
| S04 통과 | 03:12.9 | 승차 대기와 하차 요청 없음 |
| 횡단보도 46 | 02:21.8–02:35.6 | 횡단 후 버스 진입 03:07.3, 점유 중복 0프레임 |
| 횡단보도 55 | 04:29.0–04:43.7 | 횡단 후 버스 진입 04:53.1, 점유 중복 0프레임 |
| 횡단보도 7 | 03:12.9–03:36.2 | 횡단 후 버스 진입 03:38.6, 점유 중복 0프레임 |
| 횡단보도 53 | 04:19.7–04:33.6 | 횡단 후 버스 진입 04:33.9, 점유 중복 0프레임 |
| 횡단보도 3 | 04:54.4–05:11.0 | 횡단 후 버스 진입 05:13.6, 점유 중복 0프레임 |
| 무단횡단 대응 | 03:41.6–03:49.5 | 진입 17.60km/h, 버스 정차 03:44.8, 차체 간격 최저 2.49m |
| 순환로 bypass | 06:13.5 | 기존 노선의 사고차 2대 고정 |
| 순환로 returning | 07:20.1 | 기존 노선의 사고차 2대 고정 |
| 순환로 complete | 07:26.2 | 기존 노선의 사고차 2대 고정 |

앞차와 버스가 함께 접근·정차·재출발한 시계열 및 정지 대상 UUID는 lead-response.json에 있다. 앞차 경로를 수정한 중간 시험 첫 코너에서는 같은 앞차가 출구에 남았다. 횡단보도 끝과 앞차 뒤의 여유 12.45m가 차체 길이 및 기존 여유 합계 16.27m보다 짧아 횡단보도 모듈이 대기를 요구했다.

도심 30대, 순환로 10대 배치를 road/lane ID로 전 구간에서 샘플링했다. 실제 구역의 순간 최저는 {'urban': 30, 'ring': 10}이며 배정 불일치 표본은 0건이다. 신호 통과 9건 중 CARLA와 ROS의 같은 그룹에 녹색이 함께 기록된 건수는 9건이다. 운행 중 DRIVING 표본의 동작 모드별 횟수는 {2: 2549}이다.

## 차선 변경과 도로면

| 도로 | 출발 → 도착 차로 | 횡이동 관측 최저 km/h | 10~90% 양 끝 관측 |
|---|---|---:|---|
| 5 | -2 → -1 | 0.00 | 일부만 관측 |
| 37 | -1 → -2 | 21.95 | 예 |
| 37 | -2 → -1 | 25.45 | 예 |
| 2084 | -1 → -2 | 11.89 | 일부만 관측 |

차체 둘레와 중심 2935개 자세에서 도로면을 조사했다. 도로·도로선 외 분류 또는 미분류 구간 0건. 상세 접촉 지점은 pavement.json에 있다. 과거 37b530a의 road 0 lane 1 기록과 당시 최적화 후 편차 0.165m 및 0.595m 비교는 docs/validation/city-service-20261202/README.md에 있다. 같은 이름의 차로라도 현재 S04 정차 지점은 road 1이다.

## 도심 지체와 승차감

순환로 도로 ID를 제외한 전체 시뮬레이션 시간에서 인접 표본 평균 속도 0.1m/s 이상을 이동으로 판정했다. 정당한 대기와 서비스도 전체 평균에 포함했다. 명확한 빈 직선으로 분류된 시간과 속도는 각각 2.37초, 6.05km/h이다.

| 정지 중 관측한 원인 | 초 |
|---|---:|
| signal_stop_control | 63.15 |
| crosswalk_stop_control | 37.22 |
| service_dwell | 10.08 |
| unattributed | 8.13 |
| front_vehicle_with_obstacle_factor | 7.00 |
| intersection | 5.98 |
| sample_gap | 4.68 |
| obstacle_stop+road_user_stop | 1.50 |
| obstacle_stop | 0.75 |
| path_optimizer | 0.58 |
| dynamic_obstacle_stop+path_optimizer | 0.58 |
| obstacle_stop+road_user_stop+run_out | 0.27 |

종가속도 최저 -6.77m/s², 저크 범위 -14.21~18.62m/s³. 정해진 창의 모든 초과 구간은 comfort.json에 보존했다.

## 같은 교차로의 수정 전후

각 셀은 최저 km/h / 통과 초 / 거의 멈춘 사건 수다. 정당한 대기까지 포함하며, 근거리 정지점과 차량 위치는 junctions.json에서 영상 시각별로 확인할 수 있다.

| 노선 m·방향 | 기준 영상 시각 | 기준 | 최종 영상 시각 | 최종 |
|---|---|---|---|---|
| 30 right | 00:36.2 | 0.00 / 16.1 / 1 | 00:48.7 | 0.00 / 34.1 / 1 |
| 82 right | 01:14.2 | 0.00 / 15.4 / 1 | 02:15.0 | 9.77 / 6.9 / 0 |
| 162 left | 02:05.4 | 0.00 / 22.4 / 2 | 03:02.9 | 12.53 / 8.0 / 0 |
| 239 through | 03:15.4 | 0.00 / 25.6 / 2 | 03:18.0 | 0.00 / 24.8 / 1 |
| 318 left | 04:17.3 | 5.35 / 11.7 / 0 | 04:18.0 | 12.44 / 7.7 / 0 |
| 406 through | 05:32.1 | 0.00 / 23.2 / 2 | 04:41.1 | 0.00 / 15.2 / 1 |
| 468 through | 06:01.0 | 6.94 / 7.0 / 0 | 05:04.0 | 7.52 / 8.4 / 0 |
| 509 left | 06:44.5 | 11.24 / 10.7 / 0 | 05:14.7 | 14.03 / 8.6 / 0 |
| 1375 left | 09:16.5 | 8.25 / 11.3 / 0 | 07:46.8 | 13.43 / 9.0 / 0 |
| 1431 through | 09:34.5 | 4.47 / 10.8 / 0 | 08:00.7 | 11.89 / 8.9 / 0 |
| 1483 through | 10:29.9 | 12.73 / 7.4 / 0 | 08:30.4 | 12.49 / 7.6 / 0 |

## 보존 및 복원

검증 자료의 루트는 `log/s06-turn-audit-20261203-193844`다. 최초 Git 상태는 git-status.before와 preexisting.patch, 배포된 모듈 및 파라미터는 live.txt, 선택적으로 되돌릴 변경은 this-change.patch에 있다. 현재 런이 끝난 상태에서 프로젝트 루트에서 다음을 실행한다.

```bash
bash log/s06-turn-audit-20261203-193844/restore.sh
```

## 정지 원인과 재시험

첫 우회전은 신호선 통과 전의 별도 코너다. 같은 시드에서 실제 출발 앞차가 출구 공간을 막는 장면을 재현했다. ROS 65.817초에는 횡단보도 정지점이 있었지만 65.917초에는 행동 계획이 0에서 8.33m/s로 바뀌었고, 65.950초 속도 계획이 0.25m/s 출발을 명령했다. 66.017초 동일 장애물 정지점이 돌아왔다. 60–77초 구간의 기록을 배포 제동 함수로 재연했을 때 정지점이 사라진 44개 주기에 모두 제동거리 해가 없었다. 당시 앞차는 정지했고 버스 속도는 −0.00361~+0.00585m/s였다. 이미 정지한 버스가 실제로 막힌 출구를 확인한 경우에만 남은 제동거리 0으로 정지점을 보존하도록 수정했다.

| 첫 코너 | 정지 요인이 1초 미만 끊겼다가 돌아온 횟수¹ | 1km/h 미만 구간 횟수 | 0.1m/s 미만 누적 초 |
|---|---:|---:|---:|
| 앞차 경로 수정 | 30 | 7 | 16.7 |
| 보행자 접근 재현 | 28 | 8 | 15.6 |
| 최종 | 0 | 1 | 22.1 |

¹ 같은 앞차 속도가 0.36km/h 미만인 구간에서 주행 방향 30–39m의 obstruction prevention 정지 요인을 비교했다. 정상 재출발은 횟수에서 제외했다.

7번 횡단보도의 개선은 같은 보행자·지도·버스 조합에서 확인했다. 최초 앞차 시험은 횡단 중 점유가 16프레임 중복됐다. 보행자가 접근 중 횡단하는 재현에서는 176프레임으로 늘었다. 첫 계획기 수정에서는 버스가 양보했으나 보행자가 인도로 분류된 페인트 위에 멈춰 버스도 252.42m에 계속 섰다. 이 실패 주행은 protected/에 보존했다. 이후 단독 횡단 보행자가 원래의 인도 목표를 향해 걸어가 몸 전체가 표시 영역을 벗어난 뒤 정지하도록 구현했다. 두 경우 모두 검증 중 보행자를 제거하지 않았다.

최종 7번의 점유 중복은 0프레임, 차체와 보행자 사이의 최저 실측 간격은 3.77m다. 버스 정차 03:25.3, 재출발 03:37.0.

## 계획·제어 및 비상 진단

중간 통합 주행 04:33.5, 386.7m에서는 행동 계획과 path_smoother가 8.33m/s를 계속 발행했다. path_optimizer에서 QP를 반복해서 풀지 못했고 276.983초 현재 목표가 0이 됐다. 종방향 제어기의 277.567초 비상 제동은 그 뒤였다. 전방 정지선과 같은 시각에 있었지만 근거리 제동의 최초 원인은 최적화 실패였다.

중간 주행 09:21.0, 1388.35m에서는 intersection 모듈이 같은 높이의 road 37 차로 −2 차량 4573을 지목했다. 버스는 road 2358 차로 −1, 약 14.85km/h, 상대는 15.16km/h, 차체 간격 11.84m였다. 동시각 계획과 분기별 예측 차체를 대조하면 가장 가까운 가설도 약 12m 떨어졌다. 반면 상대의 3.1~3.6초 후 위치와 버스의 현재 위치를 대조하면 겹쳤다. 별도로 측정한 두 통과 경로에 상대의 관측 이동을 겹친 6초 재연에서도 간격은 각각 11.64m와 11.69m 이상이었다. 상대가 버스 주행에 반응할 가능성이 있어 반사실 재연만으로 모든 교통 조건의 안전을 보증할 수 없다. 같은 시각 dynamic_obstacle_stop은 다른 차량 4605를 지목했으며 약 106m 떨어져 있었다. 순환로 하부 차량이 이 사건의 원인이었다는 근거는 없다. 중간 주행 10:43.2에는 S06 접근 중 계획 검증기의 궤적 이동 진단이 별도로 발생했다.

최종 주행의 비상 진단은 아래와 같다. 각 원본 계획·제어 메시지는 emergency-stages.jsonl, 급제동별 영상 시각·정차 말단 속도·객체 근거는 brake-evidence.json에 있다.

| 영상 | 위치 m | km/h | 메시지 수 | 진단 |
|---|---:|---:|---:|---|
| 03:44.2 | 277.9 | 8.10 | 1 | controller_node_exe: control_state emergency occurred due to  |
| 04:34.5 | 402.9 | 7.59 | 3 | controller_node_exe: control_state emergency occurred due to , service_log_checker: response_status OK |
| 04:44.0 | 416.2 | 10.68 | 1 | controller_node_exe: control_state emergency occurred due to  |
| 06:14.6 | 888.3 | 26.09 | 3 | service_log_checker: response_status OK, topic_state_monitor_scenario_planning_trajectory: planning_topic_status Warn |

## 도심 차선 변경과 차체 편차

기준 road 2084 차선 경계에서 옆 차로 전후 45m 안에 같은 도로 ID의 차량은 없었다. 경계 2.1초 전 최적화 경로는 14.51km/h, 속도 계획은 8.86km/h로 떨어졌고, 경계에서는 각각 14.51과 3.66km/h, 실측은 4.62km/h였다. road 5의 기준 경계는 경로·속도 계획 모두 10.01km/h, 실측은 9.36km/h였다. 경계 시각과 횡이동 전체가 다르므로 아래는 보완 지표다. 전체 10–90% 측정은 앞 표와 shifts.json을 참조한다.

| 도로 | 뒷축 경계 통과 km/h | 관측한 두 중심 사이 25~75% 최저 km/h |
|---|---:|---:|
| 5 | 9.35 | 9.22 |
| 2084 | 11.97 | 11.91 |

같은 5m 구간 154개에서 뒷축 절대 편차 p95는 기준 0.843m, 최종 0.702m였다. S04 직후의 지도 대비 중앙값은 기준 입력 0.000m, 최적화 0.603m, 뒷축 0.606m, 차체 중심 0.485m다. CARLA 물리 상자 폭은 3.944m, Autoware 윤거와 좌우 오버행의 합은 4.040m다. 3.50m 차로와 실측 안전 여유를 함께 고려하면 이 위치에서 차체를 차로에 완전히 넣을 수 없다. 건축물 등 실물 제원과 3D 원본을 대조해 자산 축척 오류를 확정한 상태는 아니다.

회전 중 0.25초 간격 속도 벡터 차를 차체 측방으로 투영한 95백분위는 아래와 같다. 종가속도·저크 기준과 별개로 보고한다.

| 설정 | 횡가속도 절댓값 p95 m/s² | 횡저크 절댓값 p95 m/s³ |
|---|---:|---:|
| 기준 | 0.969 | 1.224 |
| 같은 교통의 속도 후보 | 1.235 | 1.597 |
| 최종 | 1.313 | 1.488 |

## 재현 범위 및 파일

- 로컬 소스와 시작 전 변경의 차이는 this-change.patch, 동적 정지 모듈 빌드·회귀는 clear-unit-final.log, 실제 로드된 횡단보도 바이너리와 기능 설정은 mapped-crosswalk-candidate.txt 및 live-crosswalk.txt에 있다. 기준 신호 모듈 테스트 41건, 동적 장애물 테스트 26건, 횡단보도 C++ 테스트 11건, 보행·서비스 관련 Python 테스트 75건을 별도로 실행했다.
- 중간 native.jsonl.gz, service.json.zst와 스냅숏의 압축본은 원본 체크섬과 함께 보존했다. CARLA 서버의 과거 12GB 오류 로그는 server-archive.sha256과 대조한 뒤 log/city-baseline-20261202/server-recovery.log.before-s06-restart.zst에 보존하고 같은 Town05 옵션으로 서버를 다시 시작했다.
- 발표 운행은 GT 객체와 신호 인식 입력을 사용한다. 개별 횡단 인물은 5명, 무단횡단 인물은 1명이다. S06 이후의 61번 군집 횡단은 최종 영상 범위에 포함되지 않는다. 실제 센서 성능은 평가하지 않았다. 사람이 분리된 인도 위에 있거나 앞차가 출구를 점유한 경우를 구분하며, 정당한 대기는 도심 평균에 포함했다.

## 정지선과 회전 장면 대조

영상 시각은 녹화 프레임에 맞췄다. 정지선 통과는 버스 앞부분 기준이다. 색상은 CARLA 정지선 이벤트와 Autoware 신호 그룹 메시지에서 확인했다.

| 차로 신호 그룹 / 정지선 | 버스 앞부분 통과 | CARLA / ROS | 뒷부분 통과까지 관측한 신호 |
|---|---|---|---|
| 35817 / 35804 | 02:12.0 | Green / Green | Green → Amber |
| 36025 / 36012 | 03:00.2 | Green / Green | Green → Amber → Red |
| 36249 / 36236 | 03:16.5 | Green / Green | Green → Amber → Red |
| 36265 / 36252 | 04:15.4 | Green / Green | Green → Amber → Red |
| 36153 / 36140 | 04:33.6 | Green / Green | Green → Amber → Red |
| 36599 / 36595 | 05:02.4 | Green / Green | Green → Amber → Red |
| 36473 / 36460 | 05:13.1 | Green / Green | Green → Amber → Red |
| 36615 / 36602 | 07:43.0 | Green / Green | Green → Amber → Red |
| 36537 / 36524 | 08:27.8 | Green / Green | Green → Amber |

회전·직진 교차로 안에서 연속 두 표본 모두 1km/h 미만인 모든 사건을 아래에 적었다. 시간은 해당 구간의 합계다. 짧은 표본 간격을 넘겨 정지했다고 추정하지 않았다.

| 영상 / 노선 m | 구간 및 정지선 위치 | 지속 초 | 근거리 경로 정지점 또는 현장 기록 |
|---|---|---:|---|
| 00:51.4 / 34.5 | right · outside_associated_signal | 22.27 | crosswalk obstruction prevention |
| 03:25.0 / 252.9 | through · after_entry | 11.65 | crosswalk , obstacle_stop  |
| 04:44.8 / 417.3 | through · after_entry | 4.90 | dynamic_obstacle_stop forward, dynamic_obstacle_stop anticipatory, path_optimizer outside_drivable_area |

기준에서 접근 구간까지 포함해 10km/h 미만으로 가장 오래 지체한 교차로는 406.5–438.5m였다. 지체는 76.3초이며 영상 04:36.7부터 관측됐다. 신호 정지 요인이 48.5초를 차지했다.
기준에서 엄격한 빈 직선 조건에 해당한 최저 구간은 289.1–293.3m, 영상 03:51.9, 0.87초 동안 평균 17.48km/h였다. 표본 시간이 매우 짧아 일반 구간 전체의 대표 속도로 쓰기 어렵다.

## 보행자 경로 재시험

두 번째 실패 주행 showcase에서 53번 보행자가 연석을 따라 미끄러져 횡단 종료 시간 제한을 넘겼다. 네 곳의 실제 보행자를 CARLA에 배치해 인도 경로를 국소 재시험했다. 보행자가 움직일 방향과 수직인 양쪽 폭까지 인도인지 확인한 뒤 횡단 진행 방향에서 옆으로 걷도록 했다. 네 곳 모두 보행자 몸 전체가 횡단 영역을 벗어났으며 최종 페인트 이격은 0.50–0.56m였다. 원본은 sidewalk-probe8.log다. 7번 보행 속도는 0.9m/s로 설정했다. 지도에는 보행 신호 규제 요소가 없어 기존 횡단보도 장면은 비신호 횡단보도 양보로 평가했다.

다음 통합 시험 demo에서는 3번 횡단보도의 보행자 몸이 반대편 인도에 도달한 뒤에도 지도상 정면 도착점까지 1m 이내라는 종방향 조건을 만족하지 못해 시간 초과가 발생했다. 반대편 여부, 전신의 노면 종류 및 페인트 이탈을 각각 확인하도록 수정했다. 실제 시드의 출발점과 도착점으로 단독 보행자 네 명의 횡단을 다시 시험했으며, 최종 페인트 이격은 0.50–0.57m였다. 원본은 full-crossings-probe.log다. 종료 중 ROS 파라미터 복원이 시간 초과되어 남았던 해당 시험 소유 NPC 40대는 운행 종료와 버스 정지 확인 후 기록된 ID로 정리했다. 다른 정리 단계가 실패해도 소유 교통 객체를 정리하도록 수정했다.

중간 delivery 시험은 S06 서비스까지 도착해 승객 대기와 경로 해제를 완료했지만 부모 정리 함수가 없앤 충돌 센서를 한 번 더 정리해 프로세스가 실패했다. 원래 실패 판정과 영상은 보존했다. 센서 정리 직전에 생존 여부를 검사하도록 고쳤다. 횡단보도 진단에서는 점유만으로 양보할 때 충돌 예상 시각이 없는 객체도 다룰 수 있도록 수정했다. 최종 교차로 모듈 CTest는 GTest와 정적 검사 등 5개 테스트 대상 전체가 통과했다.

기준 1,413m 직전 ROS 2336.75초에 버스는 road 27 차로 -1에서 15.47km/h였다. 가장 가까운 주행 차량은 ID 4179, road 2344 차로 -2, 19.55km/h, 평면 중심 거리 35.24m, 높이 차 0.006m였다. 같은 시간창에서 ±35m 이내의 기록된 객체 정지점은 없었다. 이 차량을 비상 진단 대상으로 특정할 근거가 없다. 별도로 road 37의 차량은 6.09m 위, 평면으로 110.58m 떨어져 있었다.

## 판정과 제한

교통 배치 난수는 20261124, Traffic Manager는 20261103, 승객 서비스는 193이다. 출발 전과 완료 후의 제어 모드 전환을 포함한 로그는 commands.json과 service/service.json에 보존했다.

도심 거리 682.3m를 평균 10km/h로 운행하려면 245.6초가 필요하다. 기록된 신호 대기 63.2초와 서비스 대기 10.1초를 그대로 유지하고 나머지 전 구간을 30km/h로 달린다고 가정하면 전체 평균은 15.84km/h다. 이 계산은 가감속 시간과 기타 대기를 0으로 본다.

종감속 기준 초과 구간을 아래에 적었다. 끝 프레임 브레이크 비율은 CARLA 제어값이다. 함께 관측한 계획 요인 하나만으로 원인을 확정할 수 없는 경우를 표시했다.

| 영상 | 위치 m | 최저 m/s² | 끝 프레임 브레이크 | 관측 |
|---|---:|---:|---:|---|
| 02:54.3 | 154.0 | -3.12 | 0.19 | 저속 정지 말단 |
| 03:44.7 | 278.5 | -6.77 | 0.80 | 진로에 들어온 무단횡단 보행자에 대한 제동 |
| 04:35.0 | 403.5 | -6.49 | 0.80 | 최적화기 경계 정지점 |
| 04:44.7 | 417.3 | -6.10 | 0.80 | 동적 장애물 대체 정지점과 횡단보도 정지점 |
| 06:14.8 | 889.3 | -4.83 | 0.35 | 궤적 발행 상태 경고 |
| 07:37.7 | 1358.9 | -3.22 | 0.19 | 근거리 신호 정지점 관측 |
| 08:10.8 | 1470.3 | -3.07 | 0.15 | 근거리 신호 정지점 관측 |

중간 delivery 영상의 420.2m에서는 정지선 정상 통과 후 직진 중 2.75초간 1km/h 미만이었다. 당시 유일한 근거리 정지점은 crosswalk 모듈의 보행자 UUID 0818467bfdad50168b0196f862dd81d2였다. 실측 속도는 0이었지만 Autoware 보행 예측은 같은 확률로 제자리, 11.8m 횡단, 인도를 따른 이동의 세 분기를 발행했다. 해당 녹화의 420-observations.json과 420-prediction.json에 근거가 있다. 보행자 재진입이 가능한 연석에서 예측을 일괄 제거하지 않았다.

사용한 로컬 변경 파일은 다음과 같다.

- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/test/test_object_filtering.cpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/dynamic_obstacle_stop_module.cpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/footprint.cpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/collision.hpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/object_stop_decision.hpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/types.hpp
- vtd_overlay/src/autoware_universe/planning/motion_velocity_planner/autoware_motion_velocity_dynamic_obstacle_stop_module/src/collision.cpp
- tools/carla_bus_course_traffic.py
- tools/carla_bus_service.py
- tools/record_bus_city_demo.py
- tools/carla_bus_crossing_walkers.py
- tools/carla_bus_native_walker.py
- tools/audit_bus_turns.py
- tools/carla_bus_lap.py
- config/carla/vehicle_profiles/fusorosa/planning/scenario_planning/common/autoware_velocity_smoother/velocity_smoother.param.yaml
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/test/test_cleared_crosswalk.cpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/scene_crosswalk.hpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/scene_crosswalk.cpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/manager.cpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/include/autoware/behavior_velocity_crosswalk_module/cleared_crosswalk.hpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/include/autoware/behavior_velocity_crosswalk_module/occupied_crosswalk.hpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/experimental/scene_crosswalk.hpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/experimental/scene_crosswalk.cpp
- vtd_overlay/src/autoware_universe/planning/behavior_velocity_planner/autoware_behavior_velocity_crosswalk_module/src/experimental/manager.cpp
- config/carla/vehicle_profiles/fusorosa/planning/scenario_planning/lane_driving/behavior_planning/behavior_velocity_planner/crosswalk.param.yaml
- docker/carla/Dockerfile.bus-realistic
- tools/tests/test_carla_bus_native_walker.py

검증 보고서는 docs/validation/presentation-20261203/city-turns.md로 추가했다. 브랜치는 work/realistic40-progress-20261130이며 HEAD와 final_middle은 작업 전과 같다. 이번 작업은 로컬 작업 트리와 기존 실행 컨테이너에 적용했다.

## 실시간 카메라 창

S01 출발 대기 상태에서 별도 터미널로 다음 명령을 실행한다. 발표 모니터에서는 CARLA 창을 선택하고 Super+왼쪽 화살표로 왼쪽 절반에 맞춘다. RViz는 오른쪽 절반에 배치한다.

```bash
SDL_VIDEODRIVER=x11 /home/a/CARLA/venv-0.9.16/bin/python tools/carla_bus_live_view.py
```
