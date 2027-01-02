# mission_manager -> 관제, tactical_search : 임무 상태 (5 Hz). 이 메시지가 0.5초 끊기면 로봇은 멈춘다
std_msgs/Header header
string state                 # STANDBY, PATROL, EMERGENCY(선포됨, 순찰을 멈추고 도크에서 나오는 중), CORRIDOR, STACK, CROSS_ENTRY, SWEEP, VERIFY, SMALL_STACK, SMALL_ENTRY, JOIN, REPORT(수색 끝 또는 정지), RETURN(상황 해제됨, 도크로 복귀 중)
uint8 mode                   # 0 대기/보고, 1 복도, 2 큰 방 교차 진입, 3 작은 방 진입과 엄호
string room
string[] robots
string[] roles               # robots 와 같은 순서
string[] rooms_done
Target[] targets
