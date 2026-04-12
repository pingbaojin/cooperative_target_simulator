rosparam set use_sim_time true

rosbag play --clock /path/to/your.bag

rosbag play --clock short.bag

# 与 12.nav_to_trans_bag.py 一致：bag 内为 world→base_link 时 world_frame 用 world 即可。
# 仅旧 bag（gps→base_link）时：use_world_gps_bridge:=true 发布静态 world→gps。