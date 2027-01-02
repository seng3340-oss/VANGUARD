# amr_detector -> mission_manager : 카메라가 알아본 대상 하나 (인지 파트와의 약속)
std_msgs/Header header       # frame_id = map (그 로봇의 SLAM 지도 좌표)
string label                 # terrorist, hostage, bomb, bag(= hazard), box, gun
float32 confidence           # 0~1
float64 x
float64 y
