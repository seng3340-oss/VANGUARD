# tactical_search -> mission_manager : 동작의 진행 상태 (5 Hz)
uint8 RUNNING=0
uint8 DONE=1          # 끝남
uint8 FAILED=2        # 못 함 (Nav2 가 거듭 실패)
uint8 EMPTY=3         # SWEEP_STEP 에서 더 볼 곳이 없음

std_msgs/Header header       # frame_id = site
string robot
uint32 task_id
uint8 state
bool ready                   # 지도, 위치, Nav2 가 모두 준비됨
float64 x                    # 지금 자세
float64 y
float64 yaw
float64 goal_x               # 가고 있는 곳과 거기서 볼 방향. 짝은 다른 자리, 다른 쪽을 고른다
float64 goal_y
float64 goal_yaw
string note
