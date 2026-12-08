# 当前帧中已匹配或新建的目标；不返回仅预测、未检测到的旧框。
int32 track_id
Detection detection
string category
# 卡尔曼修正后的中心，单位 px。
float64 center_x
float64 center_y
# 瞬时速度和窗口平均速率；valid=false 时不可使用对应数值。
bool pixel_speed_valid
float64 instant_px_s
float64 mean_px_s
bool world_speed_valid
float64 instant_mm_s
float64 mean_mm_s
