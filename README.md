# CARLA + Autoware 기반 자율주행 버스

CARLA 0.9.16 Town05에서 Autoware가 Fuso Rosa 버스를 제어한다. **2026년 12월 3일 발표 버전 `very_nice1203`은 하차벨 버튼 입력 한 번으로 S01에서 출발해 초반 도심과 순환로를 거쳐 S06 승객 서비스까지 수동 개입 없이 주행했다.** 검증 범위는 S01 → S06이다.

[전체 주행 영상 · 8분 51초](docs/validation/presentation-20261203/drive.mp4) · [교차로별 수정 전후 비교와 검증 보고서](docs/validation/presentation-20261203/city-turns.md) · [영상 장면별 시각](docs/validation/presentation-20261203/video-events.json)

## 발표 주행 결과

교통 시드 `20261124`로 도심 30대와 같은 방향 순환로 10대를 배치했다. 1차로에 고정한 사고차 두 대는 별도다. Town05 신호를 사용하고, Autoware는 CARLA가 제공하는 객체·위치·신호 정보(GT)를 입력받는다.

| 장면 | 같은 주행에서 확인한 결과 |
|---|---|
| 도심 교차로 | 신호를 받고 돈 좌·우회전 5곳에서 회전 중 재정차 0회. 첫 비신호 우회전에서는 앞차가 출구를 막아 대기 후 재출발 |
| 보행자 | 횡단보도에서 양보 후 03:37 재출발. 무단횡단에는 03:44 정차 후 03:49 재출발, 사람과 차체의 최저 간격 2.49m |
| 순환로 사고 회피 | 2차로로 회피한 뒤 1차로 복귀. 횡이동 구간 최저 속도는 각각 21.95km/h와 25.45km/h |
| 승객 서비스 | S03에서 3명 승차·5.03초 대기, 요청과 대기 승객이 없는 S04 통과, S06에서 1명 승차·5.05초 대기 |
| 안전·속도 | 버스·주변 차량 충돌 0건, 적색 진입 0건. 도심 평균 6.91km/h, 이동 중 평균 11.39km/h |

**남은 문제**는 도심 전체 평균 10km/h 미달과 승차감이다. 영상 04:34에는 경로 최적화기의 경계 정지점, 04:44에는 동적 장애물과 횡단보도 정지점이 관측됐다. 06:14에는 순환로 차선 변경 중 궤적 발행 지연 경고가 발생했다. S04 이후 일부 3.50m 차로에서는 물리 차체 폭 3.94m로 인해 중앙 주행에도 제약이 있다.

## 하차벨에서 시연 시작하기

발표 PC에서 Town05 CARLA 서버와 Fuso Rosa용 Autoware가 연결된 상태로 다음을 실행한다. 새 폴더에 영상과 ROS bag을 저장하므로 먼저 디스크 여유 공간을 확인한다.

```bash
cd /home/a/carla_pp
/home/a/CARLA/venv-0.9.16/bin/python tools/record_bus_city_demo.py   "log/show-$(date +%Y%m%d-%H%M%S)" --finish-at-s06 --button-start --video
```

하차벨 창에 출발 대기가 표시되면 **시험 운행 출발**을 한 번 누른다. AUTO 재입력 없이 S06 승객 서비스를 마치면 종료된다. 실시간으로 보려면 출발 전에 별도 터미널에서 아래 명령을 실행한다. 발표 PC에서는 카메라 창을 선택하고 **Super+←**를 누르면 CARLA가 왼쪽 절반에 맞춰진다. RViz는 **Super+→**로 오른쪽에 배치한다.

```bash
cd /home/a/carla_pp
SDL_VIDEODRIVER=x11 /home/a/CARLA/venv-0.9.16/bin/python tools/carla_bus_live_view.py
```

## Team

<table>
  <tr>
    <td align="center" width="180">
      <a href="https://github.com/YJS906">
        <img src="https://avatars.githubusercontent.com/u/56677635?v=4&amp;s=200" width="100" height="100" alt="YJS906 프로필 사진" /><br />
        <sub><b>YJS906</b></sub>
      </a>
    </td>
    <td align="center" width="180">
      <a href="https://github.com/taeyeon-gif">
        <img src="https://avatars.githubusercontent.com/u/268386106?v=4&amp;s=200" width="100" height="100" alt="taeyeon-gif 프로필 사진" /><br />
        <sub><b>taeyeon-gif</b></sub>
      </a>
    </td>
    <td align="center" width="180">
      <a href="https://github.com/Naeyeong">
        <img src="https://avatars.githubusercontent.com/u/249063177?v=4&amp;s=200" width="100" height="100" alt="Naeyeong 프로필 사진" /><br />
        <sub><b>Naeyeong</b></sub>
      </a>
    </td>
  </tr>
</table>

## 이전 검증 기록 — 2026-11-30

일반 신호, **시내 차량 30대 + 같은 방향 순환로 차량 10대**, 횡단 보행자와
승객 서비스를 포함한 자연스러운 **한 바퀴 완주**를 개발 중이다.
이 조건의 최종 완주는 아직 통과하지 못했다. 기존 데모의 전용 신호 설정은
최종 검증에 사용하지 않는다. 객체·위치·신호에는 CARLA GT 입력을 사용한다.

최근에는 위치와 속도를 같은 시뮬레이션 시각으로 결합하도록 수정했다.
직선 약 60m 재시험에서 상태 메시지의 시각별 충돌은 516건에서 0건으로 줄었고,
최고 14.58km/h, 목표 오차 15.8cm, 정지 유지 5.10초를 확인했다.
저속 제동의 급격한 감속은 남아 있어 승차감 통과나 전체 노선 성공을 뜻하지 않는다.

현재 버스의 외곽 폭 약 3.94m, 계획 충돌 외곽 약 4.04m, 질량 1,500kg을 재확인했다.
물리 모델 정상화에는 편집 가능한 차량 원본과 호환 Unreal 빌드 환경 또는 검증된
대체 모델이 필요하다. 아직 차량 크기·충돌체를 변경하지 않았다.

[변경 내용·완료 기준·시험 결과·실패·실행 및 복원 방법](docs/realistic-progress-20261130.txt) ·
[측정 근거와 현재 상태](docs/validation/realistic-progress-20261130/status.json) ·
[11월 30일 완료 기준](docs/validation/realistic-progress-20261130/acceptance.json) ·
[현재 검증 지도 스냅샷](maps/Town05Bus-realistic-20261130/README.txt)

## 이전 데모 저장 버전 — very_good-20261109

11월 9일 데모는 고정 태그 `very_good-20261109`에서 확인할 수 있다.
주변 차량20대, 승객15명이며 S02에는3명, S03·S04에는0명을 배치한다.
버스 방향 신호는 녹색25초·황색3초·적색8초로 반복하고 교차 방향은 적색으로 유지한다.
시내/순환로 상한30km/h, 교차로·정류장 접근/통과 상한20km/h다.
재부팅 후 바뀐 화면 번호를 출발 버튼 창에 전달하도록 launcher를 수정했다.

동일 소스/설정으로 **2,005.17m 한 바퀴와 승객15명 승차**를 완료했다(15분35.2초).
수동 하차벨 S03·S05도 처리했고, 버스/NPC 충돌0, 정지선14건 모두 녹색이었다.
**일시적 긴급 진단2구간, 경계 정지 기록과 실제 최고30.82km/h가 남았다.**
차체 도로 이탈은 독립 검증하지 않았으며, 엄격한 안전·안정성 기준 통과는 아니다.
이 신호 모드는 교차 방향 차량이 계속 기다릴 수 있는 전용 데모다.

[현재 복원·실행 안내](docs/very_good.txt) ·
[실행 이미지·설정·배치](config/carla/releases/very_good-20261109/manifest.json) ·
[주행 결과](docs/validation/carla-bus-demo-20261109/report.txt)

## 이전 저장 버전 — very_good-20261106

`very_good` 브랜치와 고정 태그 `very_good-20261106`으로 복원할 수 있다.
새 Autoware 실행에서 경로 생성 전 제어 신호를 기다리며 출발 버튼이 잠기는 문제를
수정했다. 관련 테스트 43개와 실제 출발 버튼 활성화를 확인했다.
이번 배치는 주변 차량 0대, S02 1명·S03 3명·S08 2명·S09 2명이며 시드는 20261106이다.
이 저장점은 승객 배치 조건의 전체 노선 완주 판정을 포함하지 않는다.

[20261106 복원·실행 안내](docs/very_good-20261106.txt) ·
[실행 이미지·설정·배치](config/carla/releases/very_good-20261106/manifest.json) ·
[버튼 수정 검증](docs/validation/carla-bus-ready-start-20261106/report.txt)

## 이전 저장 버전 — good-20261105-bell30

`good` 브랜치와 `main`에 반영한 사용자 지정 복원 버전이다.
차량 **50대**와 S01 → S02~S10 → S01 복귀 → 종료점 정차까지
**2,005.06m를 연속 주행**했다(21분14초). 버스/NPC 충돌0건,
신호 정지선14건 모두 녹색을 기록했다. 시내·순환로 상한30km/h,
교차로·정류장 접근/통과10km/h이며 순환로는1차선을 유지한다.

새 하차벨은 정류장까지30m 이하에서 무시하며 다음 정류장으로 이월하지 않는다.
관련66개 회귀 테스트는 통과했다. 이번 완주에는 벨 입력이 없어 변경 정책의
실제 늦은 벨 처리와 승하차 서비스는 별도 주행 검증이 필요하다.

**짧은 긴급정지 진단4회(제어3회·경로 급변1회)와 반복 경계 정지/차체 경계 이탈 표본이 남았다.**
연속 완주는 확인했으나 엄격한 안전·성능 기준은 미통과다.
`good`은 사용자가 선택한 복원 이름이며 무결함 인증을 뜻하지 않는다.

[현재 good 복원·실행 안내](docs/good.txt) ·
[주행 결과](docs/validation/carla-bus-bell30-full-lap-20261105/report.txt) ·
[측정값](docs/validation/carla-bus-bell30-full-lap-20261105/assessment.json) ·
[이전 good 복원점](docs/good-20261105.txt)

## 이전 상태 — 2026-11-04

**주변 차량 50대와 무작위 하차벨을 사용하는 시험은 최종 성공 기준의 연속 한 바퀴
완주가 아직 미검증이다.** 최신 차체 영역 정합 수정까지 마무리한 뒤 사용자 요청으로
64차 시험을 종료했다. 이전 45차·57차는 약 2km를 완주했지만 각각 0.4초·0.1초의
제어기 긴급 상태가 있어 최종 성공으로 인정하지 않았다.

- 최신 64차: 차량 50대 유지, 실제 이동 439.28m. S02·S04 정차·5초 대기·자동
  재출발, S03·S05 무요청 통과를 확인했다. 충돌·신호 위반·긴급 상태·차량 소실 기록은
  없으며, S06 이후와 S01 복귀는 미도달이다.
- 현재 시험 상한은 20km/h, 정류장 접근·통과는 10km/h다. 도심 교차로 접근에는
  4km/h, 교차로 내부에는 10km/h 제한을 적용하며 순환로는 1차선을 유지한다.
- 최근 시험은 녹색 30초 조건이다. 원래 녹색 10초 조건, 보행자, 실제 센서 인지와
  최신 설정의 순환로 주행은 별도 검증이 필요하다. 정지·충돌·경계 검사는 유지한다.
- 최신 수정의 관련 시험 66개가 통과했다. 이 결과가 전체 노선의 주행 성공을 뜻하지는 않는다.

[누적 작업·남은 문제·재실행 명령](docs/validation/carla-bus-auto-50-20261104/report.txt) ·
[64차 판정](docs/validation/carla-bus-auto-50-20261104/attempt-64-assessment.json) ·
[성능 측정](docs/validation/carla-bus-auto-50-20261104/attempt-64-performance.json)

## 이전 검증 이력 — 2026-10-26

**교통 차량 16대 조건의 노선 완주에 이어, 빈 도로 두 바퀴 연속 운행과 S10 무작위
하차벨 정차·5초 대기·재출발을 검증했다.** [미션 단계](docs/carla-bus-mission.md#구현-및-검증-순서)는
0·1 완료, 2~6 부분 완료다. 아래 초기 시험은 당시 조건의 이력이며,
당시 교통 시험의 판정은 `following-validation.json`의 `final_traffic_lap`을 따른다.

- 기존 작업 전체 백업, 도심 정류장 **10개**와 고정 노선, 정지 버스 확인 UI 완료.
- S01~S10 모두 오른쪽 인도에 지붕·벤치가 있는 실제 정류장 시설을 배치했다.
  `start-bus` 실행 시 복원하며, 재실행해도 중복 생성하지 않는다.
- 버스 형상·물리 충돌체 측정, 전용 차량/센서/가감속 설정 완료.
- 차량 폭으로 인한 경로 거부, 순환로 지도 태그 누락, 제동표 로딩 오류,
  목표 정지 후 기어가는 현상을 수정했다.
- **당시 속도 상한은 도심 30km/h / 서부 순환로 50km/h.** 가감속 표를 다시 측정하고
  PID 출력을 조정했다. 빈 순환로 약 478m 시험에서 실제 최고 48.48km/h,
  47.5km/h 이상 연속 7.15초와 목표 정지 5.05초를 확인했다. 충돌 0건.
  이전 10/20km/h 시험 기록도 보존한다.
- **이전 20km/h 설정의 정류장 10개 경유 완주: 1,989.83m, 충돌 0건.**
  S10 정지·재출발과 S01 목표 정지를 확인했다. 상한 20km/h, 실제 최고 18.65km/h,
  대기 포함 평균 5.06km/h다. 일시적 안전 진단 7회는 자동 회복했으며 개선 대상으로 남는다.
- **직선 경계 v2를 적용한 새 설정의 무정차 코스 완주: 2,006.91m, 충돌 0건.**
  S01→S10→S01 복귀·목표 정지를 확인했다. 기록된 정지선 통과 14건은 모두 녹색이다.
  실제 최고 속도는 도심 26.40km/h, 순환로 46.41km/h였다.
  [빈 도로 전체 주행 결과](docs/validation/carla-bus-lap-20261023/blue-boundaries-full-lap.json)
- 순환로는 첫 직선에서 바깥 3차로로 이동하고, 커브를 지난 출구 직선에서
  2차로 → 1차로로 복귀하도록 변경했다. 바깥 차로 순항 최고 48.41km/h와
  출구 복귀→S06 구간 483.78m, 충돌 0건을 확인했다. 차로 변경 상한은 20km/h다.
  [구간별 성공·실패 기록](docs/validation/carla-bus-lap-20261023/ring-section-results.json)
- 직선은 원래 중앙 경로를 유지하도록 보완했다. 같은 30km/h 상한의 직선 비교 구간에서
  바깥 차선 계획 편차 중앙값은 70.1→4.5cm, 실제 편차는 69.0→1.6cm,
  안쪽 차선 실제 편차는 73.3→6.3cm다. 버스·차선 크기와 커브의 차체 여유는 유지한다.
  도심·직선·커브 구간 시험과 v2 경계의 전체 코스를 충돌 없이 통과했다.
  짧은 커브 전후 감속과 일시적 경로 변화 안전 진단은 개선 대상으로 남는다.
  [중앙 주행 비교 결과](docs/validation/carla-bus-lap-20261023/centering-results.json)
- **최종 교통 시험: 차량 16대를 끝까지 유지하며 2,005.33m 완주.**
  S01→S10→S01 복귀·정지, 버스와 NPC 양쪽 충돌 센서 0건, 차량 소실·비정상 제어값 0건.
  정지선 통과는 녹색 13회·황색 1회였고 적색/미상 통과는 검출되지 않았다.
  실제 최고 속도는 도심 26.84km/h·순환로 46.49km/h다.
  경계 여유 폭을 1.0→1.4m로 늘리고 교차로 연결점의 폭 할당을 수정했다.
  일반 차선 변경 최소 길이 30m와 횡가속도 기반 속도 제한을 분리했다.
  현재 차로의 분리된 뒤차를 구분하며 목표 차로 뒤차 검사는 유지한다.
  GT 객체·신호 입력과 NPC 추종 보완을 적용한 한 바퀴 시험이며,
  일시적 긴급 상태 2회는 자동 회복했다. 이동 중 최신 경계 표본 649개 중
  순간 경계 밖 차체 면적이 0.1m²를 넘은 표본 5개는 개선 대상으로 남는다.
  [최종 결과와 실패 이력](docs/validation/carla-bus-lap-20261024/following-validation.json)
- **S09→S10→S01 하차벨 시범 운행을 추가했다.** 빈 도로에서 출발 전/주행 중 벨 접수,
  S10 바깥 차로 정차·5초 대기·재출발, 무요청 통과를 확인했다. UI 버튼과 Space를
  지원하며 요청이 유지되는 동안 하차벨 버튼이 빨간색으로 깜빡인다.
  [하차벨 실행·검증 안내](docs/carla-bus-service.md)
- **빈 도로 연속 두 바퀴: 4,021.57m, 충돌 0건.** 첫 바퀴 S10 무요청 통과,
  두 번째 바퀴 무작위 벨 접수·정차·5초 대기·재출발을 사용자 개입 없이 완료했다.
  S01은 두 번 모두 주행 상태로 통과했고, 지정한 두 바퀴 뒤 별도 검증 종료점에 정지했다.
  S03의 늦은 차로 변경에 의한 무진행을 출구 차로 사전 선택으로 수정했다.
  일시적 긴급 상태 5회는 회복했으며 개선 대상으로 남는다.
  [연속 순환 결과·실패 이력](docs/validation/carla-bus-loop-service-20261026/README.md)
- **승객·하차벨 네 조합을 첫 바퀴에서 확인했다.** 대기 승객 5명, 서비스 정차 8회,
  무요청 정류장 2곳 서행 통과를 확인했다. 승객이나 벨이 있으면 5초 정차 후 재출발하며,
  둘 다 없으면 정류장 주변을 10km/h 상한으로 통과한다. 기본 수동 배치는 S03 2명·S06 1명·S09 2명이다.
  두 바퀴 통합 시험은 두 번째 바퀴 S07 접근에서 실패했고, 이후 수정은 구간별로 검증했다.
  승객 판단은 직접 배치한 CARLA 액터 상태를 사용한다. 인식 기반 판단·보행/횡단 대응과
  교통 차량을 함께 둔 조건부 정차는 아직 미검증이다.
  [수요 기반 서비스 결과·실패 이력](docs/validation/carla-bus-demand-20261026/README.md) ·
  [10월 27일 재검증: 첫 바퀴 통과, 두 바퀴 시험 중단](docs/validation/carla-bus-demand-20261027/README.md)

[최종 교통 시험](docs/validation/carla-bus-lap-20261024/following-validation.json) ·
[실행 방법](docs/carla-bus-operations.md) ·
[하차벨 시범 운행](docs/carla-bus-service.md) ·
[미션 설계 및 진행 단계](docs/carla-bus-mission.md) ·
[노선·정류장](scenarios/bus/README.md) ·
[검증 지도 사본](maps/Town05Bus/README.md)

초기 검증 이력:
[20km/h 노선 완주](docs/validation/carla-bus-lap-20261022/README.md) ·
[20km/h 순환로 시험](docs/validation/carla-bus-speed-20261022/README.md) ·
[10km/h 형상·경로·정지 문제 수정](docs/validation/carla-bus-envelope-20261022/README.md)

현재 PC에서 버스를 실행하려면:

```bash
./scripts/carla/carla_autoware stop
./scripts/carla/build_bus_image
./scripts/carla/carla_autoware start-bus
# 빈 도로에서만 실행: 시작 위치를 옮긴 뒤 실제 AUTO 주행/정지 시험
./scripts/carla/validate_bus_control straight
./scripts/carla/validate_bus_control curve
./scripts/carla/validate_bus_control speed # 곡선 포함 긴 순환로 시험, 기본 20km/h
./scripts/carla/run_bus_lap # 정류장 10개 경유 코스, 서비스 정차 없이 한 바퀴
```

CARLA 서버가 먼저 실행되어 있어야 한다. 시작 명령은 버스를 STOP 상태로 생성한다.
버스는 `Town05Bus` 지도와 `selfcar-2026-carla:bus` 이미지를 사용하며,
기존 Town05 지도와 Prius 실행 이미지는 보존한다.
외부 설치 자산·새 PC 준비·백업 범위는 [버스 실행 안내](docs/carla-bus-operations.md)에 정리했다.

<details>
<summary>기반 프로젝트 Autoware 안내</summary>

<p align="center">
    <img src="https://user-images.githubusercontent.com/63835446/158918717-58d6deaf-93fb-47f9-891d-e242b02cba7b.png"
        alt="Autoware_RViz" width="75%" />
</p>

<!--- License -->
<p align="center">
    <a href="https://github.com/autowarefoundation/autoware/blob/main/LICENSE">
        <img src="https://img.shields.io/github/license/autowarefoundation/autoware?style=flat&label=License"
            alt="License" /></a>
</p>

<!--- Social Media -->
<p align="center">
    <a href="https://discord.gg/Q94UsPvReQ">
        <img src="https://img.shields.io/discord/953808765935816715?logo=discord&logoColor=white&style=flat&label=Autoware%20Discord"
            alt="Autoware Discord"></a>
    <a href="https://twitter.com/intent/follow?screen_name=AutowareFdn">
        <img src="https://img.shields.io/twitter/follow/AutowareFdn?logo=x&logoColor=white&style=flat"
            alt="Autoware Twitter / X"></a>
    <a href="https://www.linkedin.com/company/the-autoware-foundation/">
        <img src="https://img.shields.io/badge/Linkedin-Autoware%20Foundation-0a66c2?logo=linkedin&logoColor=white&style=flat"
            alt="Autoware Linkedin"></a>
</p>

Autoware is the world's leading open-source autonomous driving framework. Autoware provides a comprehensive, production-ready software stack designed to accelerate the commercial deployment of autonomous vehicles across diverse platforms and use cases.

## 🚀 Get Started

<p align="center">
    <a href="https://autowarefoundation.github.io/autoware-documentation/main/installation">
        <img src="https://img.shields.io/badge/📥_Installation-Get_Autoware_Running-2ea44f?style=for-the-badge"
            alt="Installation" /></a>
    &nbsp;&nbsp;
    <a href="https://autowarefoundation.github.io/autoware-documentation/main/demos/">
        <img src="https://img.shields.io/badge/⚡_Quick_Start-Try_the_Demo-1f6feb?style=for-the-badge"
            alt="Quick Start" /></a>
</p>

> **New to Autoware?**
>
> 1. **[Install Autoware](https://autowarefoundation.github.io/autoware-documentation/main/installation)** → Set up your environment and build the stack from source.
> 2. **[Run the Quick Start demo](https://autowarefoundation.github.io/autoware-documentation/main/demos/)** → Drive a simulated vehicle in just a few minutes.

</details>

## Selfcar 2026 VTD runtime

**2026-09-12 최신 백업(브릿지·지도 포함), 구버전 PC 업데이트:**
[Codex 인수인계 및 설치 가이드](docs/update-existing-pc-20260912.md).
고정 태그: `backup-20260912-intersection-exit`.

This branch preserves the local VTD Autoware changes as complete ROS 2 source
packages under `vtd_overlay/src/` and the runtime configuration under
`config/vtd/`. The custom overlay is built into an immutable image; host-built
`.so` files and host source/configuration mounts are not used. The base image
is fixed to
`ghcr.io/autowarefoundation/autoware@sha256:86d12e0f2504b058b54faead3a6113b5777c778899fc7a7c362e787808fdac24`.

The tracked custom overlay packages are `autoware_mission_planner_universe`,
the behavior-path planner, planner-common, lane-change and static-obstacle
modules, `autoware_behavior_velocity_traffic_light_module`, and the local
`vtd_ros2_bridge`. They are based on `autoware_universe` 0.52.0 at
`6e477c645efec33f7909095eea684474e97f5e3d`; the launch configuration baseline
is `autoware_launch` 0.52.0 at
`f942598d44b5769353167c76b784323d5c14c8c7`.

On a new Ubuntu 24.04 + ROS 2 Jazzy/Docker host, obtain the external map,
model, and VTD installation assets, then run:

```bash
git clone https://github.com/DCAM1/selfcar_2026_.git
cd selfcar_2026_
git checkout backup-20260912-intersection-exit
cp .env.example .env
# Edit .env with the external asset paths.
./scripts/verify-reproducibility.sh
./scripts/build-vtd-image.sh
./autoware routes/route_example.csv
```

See [docs/build-and-run.md](docs/build-and-run.md),
[docs/reproducibility-audit.md](docs/reproducibility-audit.md), and
[`vtd_overlay/origin.yaml`](vtd_overlay/origin.yaml) for the exact upstream
commits, external asset manifest, package provenance, and optional bridge
runtime.

The optional CSV argument map-matches a complete route after Autoware is ready:
nearby lanelets are selected using direction and forward topology, every point
is projected to the chosen centerline, sequence 1 is checked against the VTD
ego start, intermediate sequences become checkpoints, and the final sequence
becomes an in-lane goal. Use `./set_route FILE.csv` for RViz preview and to set
or safely change the route of an already running instance. Manual RViz lanelet
overrides can be saved as `corrected_route.csv`; see
[docs/build-and-run.md](docs/build-and-run.md#csv-routes).

Edit a package only under `vtd_overlay/src/`, then rerun
`./scripts/build-vtd-image.sh`; use `./scripts/verify-reproducibility.sh` to
check that source/configuration inputs remain tracked. The former direct host
`.so` mounts and host source/configuration mounts have been removed. Pull
requests run the static checks; the full image build is a manual workflow for a
self-hosted NVIDIA runner.

## CARLA 0.9.16 integration

**2026-10-22 버스 미션 전환:** 기존 결과를 백업하고 `mission/town05-bus`에서
[도심 정류장 10개와 서부 순환 노선](scenarios/bus/README.md)을 생성했다.
차로 중앙 정차, 하차벨·대기 승객 조건, 구현 단계는
[버스 미션 설계](docs/carla-bus-mission.md)를 따른다.
버스의 직진·곡선·목표 정지, 빈 도로와 후행 보완을 적용한 교통 차량 16대의 전체 노선 경유 완주를 검증했다.
S10 단일 정류장의 하차벨 UI·정차·재출발은 짧은 시범 구간과 빈 도로 두 바퀴 연속 운행에서 검증했다.
승객·벨 기반 조건부 정차는 첫 바퀴의 네 조합을 확인했으며, 연속 운행의 수정 후 전체 재검증과
인식 기반 승객 판단은 남아 있다. 상세 조건과 실패 이력은 수요 기반 서비스 검증 보고서를 따른다.

The current city setup is Town05. The latest [behavior repair and AUTO validation report](docs/carla-behavior-repair-20260922.md)
records three parked-car avoidance runs, three pedestrian-stop runs, and two
regression runs with no collisions. These results use the separate CARLA
`ground_truth` object mode; they do not demonstrate improved LiDAR detection.
Temporary stops and stronger-than-commanded braking remain documented limitations.
See the [object input mode guide](docs/carla-ground-truth.md),
[lane-change map repair](docs/carla-town05-lane-changes.md), and
[raw validation evidence](docs/validation/carla-behavior-repair-20260922/README.md).

For dense background vehicles and roaming pedestrians without restarting
Autoware, see [Town05 city traffic settings](docs/carla-city-traffic.md).
For a desktop map editor with vehicle/pedestrian placement, save/load, and
traffic count controls, see [Town05 scenario GUI](docs/carla-scenario-gui.md).
The [crosswalk stop-line update](docs/carla-stop-lines.md) places matched existing
stop lines 3 m before crosswalk centers. The [current route-block diagnosis](docs/carla-route-block-20260923.md)
identifies a lane-start projection error on long Town05 lanelets. The
[fix and VTD comparison](docs/carla-lane-start-fix-20260923.md) records the repaired
candidates, live avoidance/return, and a right-turn continuation at half simulation speed;
normal-speed planning-rate warnings remain a validation limitation.

See the earlier [Town05 repair and validation record](docs/carla-repair-20260922.md)
for the Prius calibration, CARLA planning preset, native traffic signals/crosswalks,
map preparation and runtime commands. Custom CARLA bridge changes are maintained
in `carla_overlay/src/` and rebuilt with `./scripts/carla/build_carla_image`.

This repository also contains the CARLA runtime layer developed from the final
VTD-tested image. The earlier Town01 setup starts bridge-managed NPC
vehicles, adds continuously roaming pedestrians, and follows the ego vehicle
with the CARLA spectator.

Build the runtime image after building `selfcar-2026-vtd:local`:

```bash
docker build \
  --build-arg AUTOWARE_IMAGE=selfcar-2026-vtd:local \
  -t selfcar-2026-carla:local \
  -f docker/carla/Dockerfile .
```

CARLA itself, point-cloud/Lanelet2 map assets, ML models, and generated
TensorRT engines are external runtime assets. The tested bus Lanelet2 map and
signal bundle are included under `maps/Town05Bus`; large point clouds, model
weights and generated engines are not stored in Git. With CARLA 0.9.16 installed under `/home/a/CARLA/0.9.16` and the map
and models under `/home/a/autoware_data`, prepare the Town05 map as described
above and run:

```bash
./scripts/carla/carla_run -quality-level=Low
CARLA_PERCEPTION_MODE=ground_truth ./scripts/carla/carla_autoware start-town05
./scripts/carla/carla_autoware status
```

For separate terminal commands, full restart instructions, the scenario GUI, and
the `start-town05: command not found` fix, see [the operations guide](docs/carla-operations.md).

The default object mode is `sensor`. Stop the existing runtime before switching
object modes; the launcher does not engage AUTO on startup.

The original VTD scenario adapter and matching OpenDRIVE are retained under
`tools/carla_vtd_scenario.py` and `config/carla/`. The native Town05 setup does
not use that converted scenario. See
[docs/carla-autoware-town01.md](docs/carla-autoware-town01.md) and
[docs/carla-vtd-scenario.md](docs/carla-vtd-scenario.md).

Town01's supplied Lanelet2 map has no traffic-light, stop-line, or crosswalk
regulatory elements. Vehicle and pedestrian perception and obstacle planning
are available, while traffic-rule behavior needs a CARLA-specific regulatory
map and traffic-signal bridge.

## Documentation

To learn more about using or developing Autoware, refer to the [Autoware documentation site](https://autowarefoundation.github.io/autoware-documentation/main/). You can find the source for the documentation in [autowarefoundation/autoware-documentation](https://github.com/autowarefoundation/autoware-documentation).

## Contributing

<p align="left">
    <a href="https://github.com/autowarefoundation/autoware_universe/graphs/contributors">
        <img src="https://img.shields.io/github/contributors/autowarefoundation/autoware_universe?style=flat&label=Autoware%20Universe%20Contributors"
            alt="Autoware Universe Contributors" /></a>
    <a href="https://github.com/autowarefoundation/autoware/graphs/contributors">
        <img src="https://img.shields.io/github/contributors/autowarefoundation/autoware?style=flat&label=Autoware%20Contributors"
            alt="Autoware Contributors" /></a>
</p>

<!--- Commit Activity -->
<p align="left">
    <a href="https://github.com/autowarefoundation/autoware_universe/pulse">
        <img src="https://img.shields.io/github/commit-activity/m/autowarefoundation/autoware_universe?style=flat&label=Autoware%20Universe%20Commit%20Activity"
            alt="Autoware Universe Activity" /></a>
    <a href="https://github.com/autowarefoundation/autoware/pulse">
        <img src="https://img.shields.io/github/commit-activity/m/autowarefoundation/autoware?style=flat&label=Autoware%20Commit%20Activity"
            alt="Autoware Activity" /></a>
</p>

- Make sure to follow the [Contribution Guidelines](https://autowarefoundation.github.io/autoware-documentation/main/contributing/).
- Take a look at Autoware's [various working groups](https://github.com/autowarefoundation/autoware-projects/wiki#working-group-list) to gain an understanding of any work in progress and to see how projects are managed.
- If you have any technical questions, you can start a discussion in the [Q&A category](https://github.com/autowarefoundation/autoware/discussions/categories/q-a) to request help and confirm if a potential issue is a bug or not.

## Useful resources

<!--- CI Reports -->
<p align="left">
    <a href="https://github.com/autowarefoundation/autoware/actions/workflows/health-check.yaml?query=branch%3Amain">
        <img src="https://img.shields.io/github/actions/workflow/status/autowarefoundation/autoware/health-check.yaml?style=flat&label=health-check"
            alt="health-check CI" /></a>
    <a href="https://app.codecov.io/gh/autowarefoundation/autoware_universe">
        <img src="https://img.shields.io/codecov/c/gh/autowarefoundation/autoware_universe?style=flat&label=Coverage&logo=codecov&logoColor=white"
            alt="Code Coverage" /></a>
</p>

- [Autoware Foundation homepage](https://www.autoware.org/)
- [Support guidelines](https://autowarefoundation.github.io/autoware-documentation/main/community/support/)
- [CI metrics](https://autowarefoundation.github.io/autoware-ci-metrics/)
