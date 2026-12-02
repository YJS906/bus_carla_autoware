# Town05 도심 승객 서비스 시험

기준 소스는 `work/realistic40-progress-20261130`의 `0ae8cd645ec8bce80cea5cdd9ca3774126473679`이다. 깨끗한 추적 소스에서 정상 CARLA 연결을 복구한 뒤 기존 승객 서비스로 기준을 측정했다. 기존 미추적 진단 자료 70개와 이미지 작업 디렉터리는 보존했다. 초기 연결 실패는 `log/city-baseline-20261202`에 있다.

| 시험 | 결과 |
|---|---|
| 전체 서비스 기준, 추종 여유 0.10m | S03 승객 서비스 후 257.45m에서 120초 무진행으로 중단. 충돌·적색 진입 기록 0건 |
| S04→S05 구간, 추종 여유 0.13m | 167.85m 통과, 충돌 0건. 교차로에서 다른 차로를 이용했으므로 동일 조건 비교는 전체 서비스 시험으로 수행 |

기준 주행에서 도심 경과시간은 342.05초, 주행거리는 257.85m, 전체 평균은 2.71km/h, 이동 중 평균은 6.07km/h였다. 정차한 189.28초에는 서비스 5.23초, 인접 신호 정지 제어점 71.52초, 횡단보도 정지 제어점 2.48초가 포함된다. 70.57초는 인접 제어점만으로 분류할 수 없었다. 제어점은 계획기의 의도를 나타내며 실제 양보나 앞차의 점유를 입증하려면 객체 궤적을 함께 봐야 한다. 전체 상호배타적 집계는 `baseline-delay.json`에 있다. 급감속은 2회, 최저 −4.64m/s², 저크 초과는 19회였다. 입력은 CARLA GT 객체·신호와 시뮬레이터 위치다.

가장 지체한 교차로는 노선 239.15–271.16m다. 접근 구간을 포함해 10km/h 미만이 137.90초였다. 영상 03:47.7에 정지선 접근, 04:30.9에 257.45m 정지, 05:58.1에 같은 위치에서 정지 지속을 확인했다. 마지막 정지 스냅숏에서 상류 계획 속도는 8.33m/s인데 최종 목표는 0이고 브레이크는 0.51이었다. 경로 최적화기의 고정된 현재 자세가 도로 경계 제약을 만족하지 못했다. 실제 차체 외곽과 발행된 주행 영역 경계 사이 거리 0.11453m, 필수 0.12m, 선형화한 최적화 제약식 위반 0.01833m였다. 이 시점의 다음 신호 정지점은 52.95m 전방이었다.

빈 일반 직선 추정 조건에 맞는 기준 표본은 road 1, 211.95–214.49m, 영상 03:42.1부터 0.87초뿐이었다. 평균은 10.52km/h다. 이 표본만으로 빈 도로의 순항 성능을 평가하기 어렵다. 출발·종점 주변 25m도 제외했다. 전체 평균은 의무 대기를 포함한다. 기준은 `criteria.md`에 있다.

실행 중 교차로 모듈은 `/opt/selfcar_overlay/lib`의 SHA-256 `6caa2bcf…`였고 정지 예측 시간은 4.0초였다. 기존 manifest는 다른 overlay의 파일을 해싱했다. 수정한 실행기는 실제 매핑 파일의 장치·inode를 대조하고 해시한다. 전체 목록은 `loaded-modules.json`이다. 기존 VehicleStopHorizon 단위 시험 2개와 신호·횡단·추종·서비스 정책 시험 47개가 통과했다.

## 실행 및 복원

프로젝트 루트에서 기존 Town05 Fuso Rosa 스택을 사용한다. 기존 조건과 영상·프레임 대응표를 함께 수집하는 명령은 다음과 같다. 실행마다 새 경로를 사용한다.

```bash
/home/a/CARLA/venv-0.9.16/bin/python tools/record_bus_city_demo.py log/city-service-new --video --city-through-traffic --smooth-npc-red-approaches --ring-speed-kmh 27
```

GUI 출발은 `scripts/carla/run_bus_city_demo log/city-service-panel --button-start --city-through-traffic --smooth-npc-red-approaches --ring-speed-kmh 27`이다. 정류장 대기 인원은 S03 2, S06 1, S09 2명이고 하차벨 시드는 197, 교통 시드는 20261124다. 사고 회피 영상과 회피·복귀 최저 19.53/17.02km/h 기록은 별도 순환로 시험 `../ring-incident-20261202/`에 있다.

변경 전 소스를 별도 디렉터리에 복원할 때 `git worktree add --detach ../carla_pp-0ae8cd6 0ae8cd6`을 사용한다. 실험용 ROS 값을 설정 또는 복원할 때 실행 컨테이너에서 ROS 환경을 로드하고 다음 명령을 사용한다. 기준은 0.10, 구간·재시험은 0.13이다.

```bash
docker exec selfcar-carla-autoware bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 param set /planning/scenario_planning/lane_driving/motion_planning/path_optimizer mpt.clearance.tracking_clearance_from_road 0.10'
```

기준 영상·프레임 시각·MCAP·물리 프레임·승객 서비스와 진단 스냅숏은 `log/city-baseline-20261202-retry/`, 구간 시험은 `log/city-257-section-20261202/`, 동일 시드 재시험은 `log/city-service13-full-20261202/`에 보존한다. 디스크 확보를 위해 11월 5일의 `log/bus-speed-full-lap-repeat-20261105-160320/collision-observer.jsonl`과 `log/bus-full-lap-recheck-20261105-131933/collision-observer.jsonl`은 원본과 해제 결과 일치를 확인하고 각각 `.zst`로 무손실 압축했다. `zstd -d 파일명.jsonl.zst`로 복원한다.
