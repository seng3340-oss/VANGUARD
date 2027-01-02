# mission_manager -> tactical_search : 로봇 한 대가 지금 할 동작 하나
uint8 HOLD=0          # 그 자리에 멈춤
uint8 GOTO=1          # (x, y)로 가서 yaw 를 봄
uint8 SWEEP_STEP=2    # room 에서 아직 못 본 곳이 가장 잘 보이는 자리로 한 번 이동
uint8 COVER=3         # 제자리에서 (x, y) 쪽을 비춤 (짝의 등 뒤나 테러범을 지켜봄)
uint8 GUARD=4         # (x, y)에서 문 쪽(yaw)과 뒤쪽을 번갈아 봄 (문밖 경계)
uint8 OBSERVE=5       # 대상 (x, y)를 짝과 다른 방향에서 거리를 두고 비춤
uint8 CROSS=6         # 교차 진입: 문밖 자리에서 (x, y)까지 곧은 길로 바로 들어감

std_msgs/Header header       # frame_id = site (두 로봇이 함께 쓰는 좌표)
uint32 task_id               # 새 동작마다 1씩 커짐. 늦게 온 결과를 걸러 내는 데 씀
uint8 type
string room                  # SWEEP_STEP 에서 볼 방
float64 x
float64 y
float64 yaw
float32 speed_percent        # 최고 0.26 m/s 의 몇 %인지 (순찰 50, 출동 100)
