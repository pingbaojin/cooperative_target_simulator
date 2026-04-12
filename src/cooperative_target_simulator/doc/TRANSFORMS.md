# 动态目标坐标变换链（cooperative_target_simulator）

**全局固定系**由参数 **`world_frame`** 命名，默认 **`world`**（局部 ENU：+X 东、+Y 北、+Z 天）。`global_state`、TF 位姿查询均使用该名。

与 **数据生成脚本**（如 `12.nav_to_trans_bag.py`）对齐时：脚本发布 **`world` → `base_link`**（`TransformStamped`：`p_world = R·p_base + t`，与 `geometry_msgs`/tf2 一致），本节点 **`world_frame:=world`** 即可直接 **`lookupTransform(base_link, world, …)`**，**无需** `use_world_gps_bridge`。

若仍使用**旧版**仅含 **`gps` → `base_link`** 的 bag，可开启 **`use_world_gps_bridge`**，发布静态 **`world` → `gps`**（单位变换），使树为 `world` → `gps` → `base_link`。

本文档说明节点内 **世界系 / 车体系 (base_frame) / 雷达系 (cloud_frame) / 目标体系** 的关系。

## 1. 符号约定

| 符号 | 含义 |
|------|------|
| `world_frame`（默认 `world`） | 全局 ENU；与 GPS 首帧原点对齐的局部平面 |
| `b` | 车体系，`base_frame`（如 `base_link`），与 **IMU `orientation` 所表达的车体**一致 |
| `l` | 雷达系，`cloud_frame`（如 `laser_link`），与 **输入点云 `header.frame_id`** 一致 |
| `t` | 目标固连系：长方体中心为原点，**x/y/z 与 cuboid 长/宽/高对齐**（水平面内仅 yaw） |

## 2. 位姿来源

- **主车**：`base_pos_w`（ENU）、`R_wb`（world→b，由 `Imu.orientation` 与参数 `imu/quaternion_is_base_in_world` 得到）。
- **目标世界位置**：`t.pos_w`（ENU）；航向 `t.yaw_w`（绕 ENU 天向的 yaw）。
- **雷达到车体**：TF `lookupTransform(cloud_frame, base_frame)`，即  
  **\(\mathbf p_l = R_{lb}\,\mathbf p_b + \mathbf t_{lb}\)**（同 ROS `Transform` 语义）。

## 3. 旋转链（矢量）

- **世界 → 车体系**：\(\mathbf v_b = R_{wb}\,\mathbf v_w\)。
- **世界 → 目标系（follow 模式）**：\(R_{wt} = R_{bw}\,R_z(\text{yaw\_rel})\)，即在**车体系**内绕 +Z 相对主车偏 yaw\_rel，再映射到世界；水平路面且无横滚俯仰时与「平面 yaw\_w = base\_yaw + yaw\_rel」一致。  
  **非 follow**：\(R_{wt}=R_z(\text{yaw\_w})\)（仅绕世界天向）。
- **车体系 → 目标系**：由 \( \mathbf v_w = R_{bw}\mathbf v_b = R_{wt}\mathbf v_t \) 得  
  \(\mathbf v_t = R_{wt}^\top R_{bw}\,\mathbf v_b\)。代码中 **`R_tb = R_wt.transpose() * R_bw`**，**`R_bt = R_tb.transpose()`**（target→body）。

因此（\(R_{wt}\) 列为目标系基向量在世界系表达，\(R_{bw}\) 同理对车体系）：

- **车体系 → 目标系**：\(\mathbf v_w = R_{bw}\mathbf v_b = R_{wt}\mathbf v_t \Rightarrow \mathbf v_t = R_{wt}^\top R_{bw}\,\mathbf v_b = R_{tb}\,\mathbf v_b\)。
- **目标系 → 车体系**：\(\mathbf v_b = R_{wt}^\top R_{bw}^\top\,\mathbf v_t = R_{bt}\,\mathbf v_t\)，其中 \(R_{bt}=R_{tb}^\top=R_{wb}R_{wt}\)。

目标中心在车体系：\(\mathbf p_{tb} = R_{wb}(\mathbf p_w - \mathbf p_{\text{base},w})\)。

## 4. 射线与长方体求交（为何用 \(R_{tb}\)）

长方体在 **目标系** 中与坐标轴对齐（半轴 `half`）。

车体系射线：\(\mathbf x_b = \mathbf o_b + s\,\mathbf d_b\)（雷达原点在 \( \mathbf o_b = -R_{bl}\,\mathbf t_{lb}\)）。

目标系：\(\mathbf x_t = R_{tb}(\mathbf x_b - \mathbf p_{tb}) = \mathbf o_t + s\,\mathbf d_t\)，其中  

\(\mathbf o_t = R_{tb}(\mathbf o_b - \mathbf p_{tb})\)，\(\mathbf d_t = R_{tb}\,\mathbf d_b\)。

**注意**：自由矢量用 **\(R_{tb}=R_{wt}^\top R_{bw}\)** 从车体系变到目标系；勿与错误的 **\(R_{wt}R_{bw}\)** 转置混用。

## 5. 雷达系输出

- 命中点车体系：\(\mathbf{hit}_b = \mathbf o_b + s\,\mathbf d_b\)。
- 雷达系：\(\mathbf{hit}_l = R_{lb}\,\mathbf{hit}_b + \mathbf t_{lb}\)。

## 6. Marker（RViz）

- `frame_id = cloud_frame`（雷达系）。
- 位置：\(\mathbf p_{tl} = R_{lb}\,\mathbf p_{tb} + \mathbf t_{lb}\)。
- 姿态：目标轴在雷达系下为 \(R_{lb}\,R_{bt}\)，即 **`R_lt = R_lb * R_bt`**（与 `geometry_msgs/Pose` 中「目标局部系相对 header 系」一致）。

## 7. 与载体「朝向不一致」的常见原因

1. **参数 `target/<i>/yaw`**（跟随模式下为相对载体航向）非 0 — 仿真正是如此设计。  
2. **IMU 所在坐标系与 `base_frame` 不一致**（如 IMU 为 `mems` 但未与 `base_link` 外参对齐）。  
3. **TF `base_link`→`laser_link` 与实车安装不一致**，或 **点云实际并非 `cloud_frame`**。  
4. **RViz Fixed Frame** 与 TF 树不一致，导致视觉上的「歪」。

### 7.1 ENU 航向角约定（本节点内部一致）

- **world** 为 ENU：**+X 东、+Y 北、+Z 天**。  
- **`base_yaw_w`** / `yawToQuat(yaw)`：绕 **+Z** 的 yaw，**0 表示车体前向（+X_b）指向 ENU 的 +东（+X_w）**；**π/2** 时前向指向 **+北**。  
  代码：`base_yaw_w = atan2(R_bw(1,0), R_bw(0,0))`（`R_bw`：车体系→世界系）。  
- 导航/惯导常给 **「相对北」航向**（车头朝北为 0）：可与 **`atan2(R_bw(0,0), R_bw(1,0))`**（本节点 debug 中记为 `yaw_north_deg`）对照 KF-GINS。  
- 若与外部文档比较时混用「相对东」与「相对北」，会差约 90° 或符号不一致。

### 7.2 精准排查：参数 `localization/debug_pose:=true`

周期性打印：**位姿来自 TF 还是 GPS 回退**、**world↔base 是否因时间戳失败而改用 TF 最新时刻**、**base 在 `world_frame` 下位置**、**yaw_east_deg / yaw_north_deg**、点云时间与 TF 时间差。  

- 若出现 **`TF_latest(world)=1`**：点云时刻在 TF 缓冲中找不到对应变换，已用 **最新 TF**，易与点云不同步 → 表现为「地面系相对车滑移、速度不对」。应检查 **`use_sim_time`**、**bag 是否 `--clock`**、点云与 `/tf` 是否同一时间轴。  
- 若 **`src=GPS_FALLBACK`** 且已开 `use_tf_world_base`：本帧 **未用到 `/tf`**，与 bag 轨迹混看会错乱；可关闭 `tf_fallback_gps_imu` 或修好 TF 查询。

## 8. 相关话题

- `rel_state`：车体系相对位姿；`global_state`：ENU；`telemetry`：距离与显式 yaw/四元数。

## 9. 遮挡（对原始点云）

- **注入**：对每个离散束线 `(az_i, ring)` 在多个目标间只保留 **最近距离** 的合成回波（模拟单次返回）。
- **原始点剔除**（默认 `occlusion/use_per_point_ray=true`）：对每点沿 **实际方向** \(\mathbf d=\mathbf p/\|\mathbf p\|\) 与 **所有** 目标长方体求射线–盒子交，取 **最小** 遮挡距离 \(r_{\mathrm{block}}\)（激光系下）；若 \(\|\mathbf p\| > r_{\mathrm{block}} + \texttt{occlusion/range\_margin}\)，则认为该点落在目标后方，**剔除**。
- 设为 `false` 时回退为按 **离散束线** 与 `beam_min_range` 比较（更快，近似更强）。
