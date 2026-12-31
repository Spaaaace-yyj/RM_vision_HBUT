string number
string type
float32 distance_to_image_center
float32 distance_to_camera_center
geometry_msgs/Pose pose
float32 yaw_raw
float32 yaw_best
float64[16] measurement_covariance
# 2027 新装甲板（点阵屏）标识：true 时 number 可能为空/误读，
# 下游 tracker 按几何(位置+朝向)匹配而不是按 number 匹配。
bool new_armor
