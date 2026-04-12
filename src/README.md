# Cooperative Target Simulator (ROS1 + PCL)

一个 ROS1 节点：订阅真实激光雷达点云与载体 GPS/IMU，在点云中注入两个虚拟协同目标（长方体点云），并对原始背景点做遮挡剔除；同时发布目标在 `base_link` 下的相对位姿。

## 功能

- 订阅：
  - `/velodyne_points` (`sensor_msgs/PointCloud2`)
  - `/gps/fix` (`sensor_msgs/NavSatFix`)
  - `/imu/data` (`sensor_msgs/Imu`)
- 发布：
  - `/sim_coop_points` (`sensor_msgs/PointCloud2`)
  - `/coop_targets/rel_state` (`geometry_msgs/PoseArray`)

## 构建（catkin）

将本包放入 catkin 工作空间的 `src/` 下：

```bash
catkin_make
source devel/setup.bash
```

## 运行

```bash
roslaunch cooperative_target_simulator cooperative_target_simulator.launch
```

## 参数说明（节选）

- `~base_frame`：默认 `base_link`
- `~world_frame`：全局坐标系名，默认 **`world`**（局部 ENU）；与 `nav_to_trans_bag` 等工具发布的 **world→base_link** 父系名一致。旧 bag 仅 **gps→base_link** 时可用 launch 的 **`use_world_gps_bridge`** 桥接
- `~target/count`：默认 2
- `~target/0/initial_pos`：目标0世界系初始位置 `[x,y,z]` (m)
- `~target/0/velocity`：目标0世界系速度 `[vx,vy,vz]` (m/s)
- `~target/0/yaw`：目标0初始偏航 (rad)
- `~cuboid/length,width,height`：长方体尺寸 (m)
- `~lidar/horizontal_resolution_deg`：水平角分辨率 (deg)
- `~lidar/vertical_angles_deg`：32线垂直角列表 (deg)

