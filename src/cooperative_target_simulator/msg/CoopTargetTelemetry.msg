# 单目标：相对载体（base_frame）的距离与姿态，以及 ENU 全局位置与航向（仿真模型仅为绕 Z 的 yaw）
float64 distance_3d          # 目标中心相对载体原点（车体系原点）的欧氏距离 (m)
float64 distance_xy          # 上述矢量在水平面 (x-y) 上的模长 (m)
float64 yaw_relative_rad     # 目标航向相对载体航向，范围约 [-pi, pi] (rad)
geometry_msgs/Quaternion orientation_relative  # 车体系下仅绕 Z 的相对姿态（与 yaw_relative_rad 一致）
float64 yaw_global_rad       # ENU 世界系下目标航向 (rad)
geometry_msgs/Vector3 position_enu             # ENU 中目标位置 (m)，与 world_frame 一致
geometry_msgs/Quaternion orientation_global    # ENU 下仅绕 Z 的全局姿态（与 yaw_global_rad 一致）
