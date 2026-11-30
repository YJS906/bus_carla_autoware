2026-11-30 실제 검증 입력 지도 스냅샷

현재 워크스테이션의 /home/a/autoware_data/maps/Town05Bus를 보존한 사본이다.
lanelet2_map.osm SHA256:
a5d0dd904788ab40e24bf37483db5724a601666c9d5272aa3abd917fa50a0757

이 지도를 이용해 저장 노선을 다시 생성했다. 기존 1,998.634m 노선과 출처 해시를
제외한 모든 필드, 정류장 CSV가 같았다. 노선과 서비스 참조 해시만 함께 갱신했다.
현재 지도와 노선의 일치를 뜻하며 전체 노선 안전/차체 경계/승차감 인증은 아니다.
기존 maps/Town05Bus 폴더의 과거 고정 사본과 very_good 태그는 보존한다.

기존 설치 지도를 덮어쓰지 말고 빈 후보 디렉토리에 먼저 복원한다.
압축된 파일은 원래 이름으로 풀고, 나머지 JSON/YAML도 복사한다.

  mkdir /tmp/Town05Bus-realistic-review
  cp maps/Town05Bus-realistic-20261130/*.json \
     maps/Town05Bus-realistic-20261130/map_projector_info.yaml /tmp/Town05Bus-realistic-review/
  for f in maps/Town05Bus-realistic-20261130/*.gz; do
    gzip -dc "$f" > "/tmp/Town05Bus-realistic-review/$(basename "$f" .gz)"
  done

manifest.json의 files는 압축 전 파일 SHA256이다. 모든 복원 파일을 확인한 다음
기존 Town05Bus 폴더를 백업하고 후보를 설치한다. 실제 운행을 종료한 상태에서 한다.
외부 pointcloud_map.pcd는 manifest.json의 external_files 해시와 크기를 대조해
기존 CARLA 설치에서 복사한다. CARLA 바이너리/pointcloud/ML 모델은 포함하지 않는다.

지도 설치 후 호스트의 생성기 기본 경로는 /home/a/autoware_data/maps/Town05Bus다.
정류장 시설·신호 연결은 기존 start-bus 절차를 따른다. 이 스냅샷 복원 자체가
모델 정상화나 최종 40대 통합 주행 검증을 수행하는 것은 아니다.
