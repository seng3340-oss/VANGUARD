# 여러 번의 탐지를 하나로 모은 대상
uint32 id
string label                 # terrorist, hostage, bomb, bag, box, transparent_box, unknown(라이다로만 찾아 종류를 모름)
bool confirmed               # 필요한 확인(위험 물건은 두 방향)을 마침
uint32 hits
float32 confidence
float64 x                    # site 좌표
float64 y
float64 map_x                # 맵 좌표(RViz 에서 보이는 값)
float64 map_y
