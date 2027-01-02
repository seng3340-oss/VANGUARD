# CCTV가 한 상황에 부여한 번호다. 관제에서 요청한 ID와 같은지 확인한 뒤 좌표를 사용한다.
uint64 situation_id

# 탐지 발행을 중지하기 직전에 발행한 대상의 최종 위치다.
# header.frame_id는 지도 좌표계, header.stamp는 대상의 마지막 관측 시각이다.
# point의 x, y, z는 미터 단위다. 서비스가 실패하면 기본값을 실제 위치로 사용하지 않는다.
geometry_msgs/PointStamped position
