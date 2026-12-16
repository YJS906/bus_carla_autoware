# 검증에 사용한 Town05 버스 지도

기존 Town05 지도의 사용자 속도 설정과 신호 연결을 보존하고, 원본 OpenDRIVE의
연결 관계와 점선/차선 변경 허용을 확인한 경계 16개를 추가 복원한 지도다.
경계 위치나 도로 폭은 바꾸지 않았다. 기존 93개 공유 경계에 더해, 버스 지도에서는
road 25의 +1/+2 사이 경계 6522를 추가 복원했다. 양쪽 차선 전체를 각각 맞추면
연결부 오차로 제외되던 경계로, 공유 선 자체를 70개 지점에서 대조했다.
실제 점선 및 양방향 차선 변경 허용을 확인했으며 최대 위치 차이는 약 4.1cm다.
S02 진입을 위해 road 8의 +1/+2 사이 경계 2087도 복원했다. 원본에서 처음
0.1384m는 도색 없음·양방향 변경 허용이고 이후는 점선·양방향 허용이다.
128개 내부 표본의 최대 위치 차이는 0.000018m 미만이다. 이 짧은 연결부 예외는
road 8에만 적용하며 실선·금지 태그는 유지한다. 두 경계의 근거는
`carla_bus_lane_seam_report.json`에 기록한다.
도심 속도 태그는 30km/h, 서부 순환로 road 36/37은 50km/h로 설정한다.
버스 노선 시험에서 비교차로 구간의 바깥 도로 경계·반대 방향 구분선 212개를
추가 분류했다. 같은 방향의 내부 경계는 유지하며, 교차로 전체 외곽까지
분류하는 도구는 아니다. 근거는 `carla_bus_road_edge_report.json`에 기록했다.
촬영에 사용한 지도에는 경계 179곳의 포장면 여유 폭을 기록했다.
이 여유 폭은 버스 차체의 공간을 계산하는 데 사용하며, 차선 형상과 통행 권한은 유지한다.
측정 원본은 `config/carla/bus/town05_paved_margins.json`, 설치 기록은
`carla_bus_straight_margin_report.json`이다.
`manifest.json`에 압축 전 파일과 외부 pointcloud의 SHA256을 기록했다.

기존 Town05 설치가 있다면 다음 명령으로 별도의 Town05Bus 지도를 생성한다.
원본 Town05는 변경하지 않으며, 재실행 시 기존 버스 지도 편집도 보존한다.

```bash
./scripts/carla/carla_autoware stop
./scripts/carla/prepare_bus_map
```

### 신호 정지선

Town05_Opt의 54개 신호 접근 방향을 각각 노면 위 10m에서 진행 방향이 위로 오도록
촬영했다. 수평 시야각 90°, 800×1000픽셀 영상에서 1m는 약 40픽셀이다.
`config/carla/bus/town05_signal_paint.csv`의 기준 좌표와 진행 벡터는 CARLA 좌표계다.
마지막 열은 기존 정지선에서 각 차로의 첫 흰 가로선 시작 가장자리까지 거리(m)다.
횡단보도 경계가 첫 가로선인 곳도 있다.

`prepare_bus_map`의 마지막 단계에서 가장 가까운 차로의 도색에 맞춰 신호 정지선을 옮긴다.
횡단보도 폴리곤과는 최소 0.10m를 남긴다. 36105번은 이 조건 때문에 도색보다
약 0.16m 먼저 정지선이 위치한다. 정지 표지판의 정지선은 그대로 둔다.
`carla_stop_line_report.json`은 도색 보정 전 횡단보도 기준 배치 기록이다.
Fuso Rosa의 `traffic_light.stop_margin`은 보정된 선에서 앞범퍼까지 0.4m다.

### 지도 복원

이 폴더의 Lanelet2 지도와 신호 설정을 복원하려면
아래 명령을 **새로운 빈 Town05Bus 폴더에서만** 실행한다. 기존 폴더를 교체할 때는
먼저 백업한다. CARLA 원본 에셋, 329MiB pointcloud, ML 모델은 외부 설치 자산이다.

```bash
mkdir /home/a/autoware_data/maps/Town05Bus
cp maps/Town05Bus/*.json maps/Town05Bus/map_projector_info.yaml /home/a/autoware_data/maps/Town05Bus/
gzip -dc maps/Town05Bus/lanelet2_map.osm.gz > /home/a/autoware_data/maps/Town05Bus/lanelet2_map.osm
gzip -dc maps/Town05Bus/carla_lane_change_report.json.gz > /home/a/autoware_data/maps/Town05Bus/carla_lane_change_report.json
cp /home/a/autoware_data/maps/Town05/pointcloud_map.pcd /home/a/autoware_data/maps/Town05Bus/
```

`carla_lane_change_report.json.gz`는 각 경계의 허용/제외 근거를 기록한다.
교차로·서로 다른 방향·실선·불연속 도로·기존 사용자의 금지 태그는 허용으로 바꾸지 않는다.
