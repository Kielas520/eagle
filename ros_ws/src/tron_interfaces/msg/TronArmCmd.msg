# TRON2 双臂末端位姿指令（仿真 / 未来真机 MoveP 共用语义）
# 坐标系：base_Link（与 SDK request_movep 一致）

std_msgs/Header header
geometry_msgs/Pose left_pose
geometry_msgs/Pose right_pose
bool control_left
bool control_right
string mode          # goto | track | stop
float32 duration     # goto 插值时长（秒），track 可忽略
float32 max_joint_step  # 0=用节点默认 max_joint_step_rad；-1=不限步长（真机 FK 镜像等）
