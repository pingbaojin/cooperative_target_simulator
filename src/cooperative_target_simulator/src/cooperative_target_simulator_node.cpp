/**
 * @file cooperative_target_simulator_node.cpp
 * @brief 协同目标点云仿真节点
 *
 * 全局坐标系由参数 `world_frame` 指定，默认名为 **world**（局部 ENU，与 `global_state`、TF 一致）。
 * 与 nav→bag 工具一致：bag 中 Transform 为 **p_parent = R·p_child + t**（父=world，子=base_link）。本节点 lookupTransform(base, world) 得 **p_b = R·p_w + t**（world→base），语义与 tf2 一致。
 *
 * @copyright Copyright (c) 2025 pingbaojin
 * @license BSD-3-Clause（与 package.xml 中声明一致）
 *
 * @author pingbaojin
 * @email pingbaojin@163.com
 *
 * 未经许可不得用于商业用途；引用请注明出处。
 */

#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/Imu.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Pose.h>
#include <visualization_msgs/MarkerArray.h>
#include <visualization_msgs/Marker.h>

#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <cooperative_target_simulator/CoopTargetsTelemetry.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <mutex>
#include <unordered_map>
#include <vector>
#include <string>
#include <cmath>
#include <limits>

namespace
{
constexpr double kDeg2Rad = M_PI / 180.0;
constexpr double kRad2Deg = 180.0 / M_PI;

inline double wrapToPi(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a < -M_PI) a += 2.0 * M_PI;
  return a;
}

// 水平方位 az 是否落在以 center 为中心、半宽 half_width 的短弧上（处理 ±π 环绕，避免 az_i 连续区间漏扫）
inline bool azimuthInSector(double az, double center, double half_width)
{
  return std::abs(wrapToPi(az - center)) <= half_width + 1e-6;
}

// tf2 规范坐标系名不带前导 '/'；参数与 bag 中可能带 '/'，统一后便于与 Buffer 内已有帧匹配
inline std::string tfFrameCanonical(std::string s)
{
  while (!s.empty() && s.front() == '/')
    s.erase(0, 1);
  return s;
}

struct TfStampLookupResult
{
  geometry_msgs::TransformStamped tf;
  bool used_latest_time{false};  // true：按点云时间查失败，已改用 ros::Time(0) 最新位姿
};

// 先按 stamp 查询；失败时再试最新位姿（适用于播包初期 TF 未到、或点云时间与 /tf 时间基不一致）
inline TfStampLookupResult lookupTfStampOrLatest(tf2_ros::Buffer& buf,
                                                 const std::string& target_raw,
                                                 const std::string& source_raw,
                                                 const ros::Time& stamp)
{
  TfStampLookupResult out;
  const std::string target = tfFrameCanonical(target_raw);
  const std::string source = tfFrameCanonical(source_raw);
  const ros::Duration d_short(0.05);
  const ros::Duration d_long(0.2);
  try
  {
    out.tf = buf.lookupTransform(target, source, stamp, d_short);
    return out;
  }
  catch (const tf2::TransformException& e0)
  {
    if (stamp.isZero())
      throw;
    try
    {
      out.tf = buf.lookupTransform(target, source, ros::Time(0), d_long);
      out.used_latest_time = true;
      return out;
    }
    catch (const tf2::TransformException&)
    {
      throw e0;
    }
  }
}

struct EcefOrigin
{
  bool initialized{false};
  double lat0_rad{0.0};
  double lon0_rad{0.0};
  double alt0_m{0.0};
  Eigen::Vector3d ecef0{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_ecef_to_enu{Eigen::Matrix3d::Identity()};
};

// WGS84 constants
constexpr double kA = 6378137.0;                     // semi-major axis
constexpr double kF = 1.0 / 298.257223563;           // flattening
constexpr double kB = kA * (1.0 - kF);
constexpr double kE2 = 1.0 - (kB * kB) / (kA * kA);  // first eccentricity squared

inline Eigen::Vector3d llaToEcef(double lat_rad, double lon_rad, double alt_m)
{
  const double sin_lat = std::sin(lat_rad);
  const double cos_lat = std::cos(lat_rad);
  const double sin_lon = std::sin(lon_rad);
  const double cos_lon = std::cos(lon_rad);
  const double N = kA / std::sqrt(1.0 - kE2 * sin_lat * sin_lat);

  const double x = (N + alt_m) * cos_lat * cos_lon;
  const double y = (N + alt_m) * cos_lat * sin_lon;
  const double z = (N * (1.0 - kE2) + alt_m) * sin_lat;
  return Eigen::Vector3d(x, y, z);
}

inline Eigen::Matrix3d ecefToEnuRotation(double lat_rad, double lon_rad)
{
  const double sin_lat = std::sin(lat_rad);
  const double cos_lat = std::cos(lat_rad);
  const double sin_lon = std::sin(lon_rad);
  const double cos_lon = std::cos(lon_rad);

  Eigen::Matrix3d R;
  // ENU = R * ECEF
  R << -sin_lon,            cos_lon,           0.0,
       -sin_lat * cos_lon, -sin_lat * sin_lon, cos_lat,
        cos_lat * cos_lon,  cos_lat * sin_lon, sin_lat;
  return R;
}

inline bool navSatFixValid(const sensor_msgs::NavSatFix& fix)
{
  if (fix.status.status == sensor_msgs::NavSatStatus::STATUS_NO_FIX) return false;
  if (!std::isfinite(fix.latitude) || !std::isfinite(fix.longitude) || !std::isfinite(fix.altitude)) return false;
  return true;
}

struct TargetState
{
  // --- 模式 A：世界系独立运动（不跟随主车 GPS）---
  Eigen::Vector3d pos_w{Eigen::Vector3d::Zero()};  // ENU world
  Eigen::Vector3d vel_w{Eigen::Vector3d::Zero()};  // m/s in world
  double yaw_w{0.0};                               // rad in world
  double yaw_rate{0.0};                            // rad/s

  // --- 模式 B：跟随主车（相对量定义在车体系 base：x 前 y 左 z 上）---
  Eigen::Vector3d offset_b{Eigen::Vector3d::Zero()};  // 相对主车的位置 (m)
  Eigen::Vector3d vel_b{Eigen::Vector3d::Zero()};   // 相对速度，车体系 (m/s)，使相对位置随时间变化
  Eigen::Vector3d accel_b{Eigen::Vector3d::Zero()}; // 车体系相对加速度 (m/s²)，用于变速
  double vel_b_horiz_max{0.0};                      // 水平合成速上限 (m/s)，0 表示不限制
  double rel_speed_sine_amp{0.0};                   // 纵向相对速度正弦扰动幅值 (m/s)，叠加在 x 方向
  double rel_speed_sine_hz{0.0};                    // 正弦扰动频率 (Hz)
  double rel_speed_sine_phase{0.0};                 // 正弦扰动初相 (rad)
  double yaw_rel{0.0};                              // 目标航向相对主车航向 (rad)
  double yaw_rel_rate{0.0};                         // 相对航向角速度 (rad/s)

  void updateWorld(double dt)
  {
    pos_w += vel_w * dt;
    yaw_w = wrapToPi(yaw_w + yaw_rate * dt);
  }

  // 主车转弯时：offset_b 仍在车体轴上，故相对几何随主车姿态一起转；vel_b 在车体系积分产生变道等效果
  void updateFollow(double dt,
                    double sim_time_sec,
                    const Eigen::Matrix3d& R_bw,
                    const Eigen::Vector3d& base_pos_w,
                    double target_dist_min,
                    double target_dist_max)
  {
    if (dt > 0.0 && std::isfinite(dt)) vel_b += accel_b * dt;

    Eigen::Vector3d v_eff = vel_b;
    if (rel_speed_sine_amp != 0.0 && rel_speed_sine_hz > 0.0 && std::isfinite(sim_time_sec))
    {
      v_eff.x() += rel_speed_sine_amp *
                    std::sin(2.0 * M_PI * rel_speed_sine_hz * sim_time_sec + rel_speed_sine_phase);
    }

    if (vel_b_horiz_max > 0.0)
    {
      const double rh = std::hypot(v_eff.x(), v_eff.y());
      if (rh > vel_b_horiz_max && rh > 1e-9)
      {
        const double s = vel_b_horiz_max / rh;
        v_eff.x() *= s;
        v_eff.y() *= s;
      }
    }

    offset_b += v_eff * dt;
    yaw_rel = wrapToPi(yaw_rel + yaw_rel_rate * dt);

    double r = std::hypot(offset_b.x(), offset_b.y());
    if (std::isfinite(r) && r > 1e-6)
    {
      double r_min = target_dist_min;
      double r_max = target_dist_max;
      if (r_max < r_min) std::swap(r_min, r_max);
      if (r_max < 0.0) r_max = 0.0;

      double r_clamped = r;
      if (r < r_min) r_clamped = r_min;
      else if (r > r_max) r_clamped = r_max;
      if (std::abs(r_clamped - r) > 1e-6)
      {
        const double scale = r_clamped / r;
        offset_b.x() *= scale;
        offset_b.y() *= scale;
      }
    }

    pos_w = base_pos_w + R_bw * offset_b;
    // 目标姿态：车体系内绕 +Z_b 转 yaw_rel，再映射到世界（与平面 yaw_w=base+yaw 在水平路面等价；有横滚俯仰时仍以车体纵轴为基准）
    {
      const Eigen::Matrix3d R_wt = R_bw * Eigen::AngleAxisd(yaw_rel, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Vector3d x_w = R_wt * Eigen::Vector3d::UnitX();
      yaw_w = std::atan2(x_w.y(), x_w.x());
    }
  }
};

struct BeamKey
{
  int az_idx{0};
  int ring{0};
  bool operator==(const BeamKey& other) const { return az_idx == other.az_idx && ring == other.ring; }
};

struct BeamKeyHash
{
  std::size_t operator()(const BeamKey& k) const noexcept
  {
    return (static_cast<std::size_t>(k.az_idx) << 16) ^ static_cast<std::size_t>(k.ring);
  }
};

inline bool rayBoxIntersection(const Eigen::Vector3d& ray_o,
                               const Eigen::Vector3d& ray_d,
                               const Eigen::Vector3d& half,
                               double* t_hit)
{
  // Axis-aligned box centered at origin: [-half, +half]
  double tmin = 0.0;
  double tmax = 1e9;

  for (int i = 0; i < 3; ++i)
  {
    const double o = ray_o[i];
    const double d = ray_d[i];
    const double minb = -half[i];
    const double maxb = half[i];

    if (std::abs(d) < 1e-9)
    {
      if (o < minb || o > maxb) return false;
      continue;
    }

    double t1 = (minb - o) / d;
    double t2 = (maxb - o) / d;
    if (t1 > t2) std::swap(t1, t2);
    tmin = std::max(tmin, t1);
    tmax = std::min(tmax, t2);
    if (tmin > tmax) return false;
  }

  if (tmax < 0.0) return false;
  const double t = (tmin >= 0.0) ? tmin : tmax;
  if (t < 0.0) return false;
  *t_hit = t;
  return true;
}

}  // namespace

class CooperativeTargetSimulatorNode
{
public:
  explicit CooperativeTargetSimulatorNode(ros::NodeHandle nh, ros::NodeHandle pnh)
    : nh_(std::move(nh)), pnh_(std::move(pnh)), tf_buffer_(ros::Duration(10.0)), tf_listener_(tf_buffer_)
  {
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("world_frame", world_frame_, "world");
    // true：world↔base 位姿从 /tf 查询（lookupTransform(base, world)）；false：沿用 GPS+IMU
    pnh_.param<bool>("localization/use_tf_world_base", use_tf_world_base_, false);
    // TF 不可用时是否回退到 GPS+IMU（建议 true，避免无 TF 时节点完全不工作）
    pnh_.param<bool>("localization/tf_fallback_gps_imu", tf_fallback_gps_imu_, true);
    // true：周期性打印位姿来源、TF 是否回退到最新时刻、ENU 航向两种定义，便于与 KF-GINS 对照
    pnh_.param<bool>("localization/debug_pose", debug_pose_, false);

    pnh_.param<std::string>("cloud_in", cloud_in_, "/lslidar_point_cloud");
    pnh_.param<std::string>("cloud_frame", cloud_frame_, "laser_link");
    pnh_.param<std::string>("gps_in", gps_in_, "/fix");
    // 空字符串：不订阅 IMU（位姿由 TF 提供，或 GPS 回退时用单位姿态）
    pnh_.param<std::string>("imu_in", imu_in_, "");

    pnh_.param<std::string>("cloud_out", cloud_out_, "/sim_coop_points");
    pnh_.param<std::string>("rel_state_out", rel_state_out_, "/coop_targets/rel_state");
    pnh_.param<std::string>("global_state_out", global_state_out_, "/coop_targets/global_state");
    pnh_.param<std::string>("telemetry_out", telemetry_out_, "/coop_targets/telemetry");
    pnh_.param<std::string>("marker_out", marker_out_, "/coop_targets/markers");

    pnh_.param<double>("cuboid/length", cuboid_L_, 4.5);
    pnh_.param<double>("cuboid/width", cuboid_W_, 1.8);
    pnh_.param<double>("cuboid/height", cuboid_H_, 1.5);

    pnh_.param<double>("lidar/horizontal_resolution_deg", horiz_res_deg_, 0.18);
    pnh_.getParam("lidar/vertical_angles_deg", vert_angles_deg_);

    pnh_.param<double>("occlusion/range_margin", range_margin_, 0.15);
    // true：原始点按实际射线与长方体求最近遮挡距离（推荐）；false：按离散束线 (az_i,ring) 近似（更快）
    pnh_.param<bool>("occlusion/use_per_point_ray", occlusion_use_per_point_ray_, true);

    pnh_.param<bool>("imu/quaternion_is_base_in_world", imu_q_is_base_in_world_, true);

    // true：目标相对主车（车体系 offset + vel），随 GPS/IMU 一起运动；false：旧版世界系独立运动
    pnh_.param<bool>("target/follow_gps", follow_gps_, true);

    pnh_.param<double>("target/dist_min", target_dist_min_, 0.0);
    pnh_.param<double>("target/dist_max", target_dist_max_, 1e9);
    pnh_.param<bool>("ego/enable_marker", ego_enable_marker_, true);
    pnh_.param<double>("ego/length", ego_L_, 4.8);
    pnh_.param<double>("ego/width", ego_W_, 2.0);
    pnh_.param<double>("ego/height", ego_H_, 1.6);

    int target_count = 2;
    pnh_.param<int>("target/count", target_count, 2);
    targets_.resize(std::max(0, target_count));
    for (int i = 0; i < static_cast<int>(targets_.size()); ++i)
    {
      std::vector<double> p, v;
      pnh_.getParam("target/" + std::to_string(i) + "/initial_pos", p);
      pnh_.getParam("target/" + std::to_string(i) + "/velocity", v);
      double yaw = 0.0;
      pnh_.param<double>("target/" + std::to_string(i) + "/yaw", yaw, 0.0);
      double yaw_rate_param = 0.0;
      pnh_.param<double>("target/" + std::to_string(i) + "/yaw_rate", yaw_rate_param, 0.0);

      if (follow_gps_)
      {
        // initial_pos: 车体系相对位置 [前, 左, 上] (m)；velocity: 车体系相对速度 (m/s)
        // yaw: 相对主车航向的偏角 (rad)；yaw_rate: 相对航向角速度 (rad/s)
        if (p.size() == 3) targets_[i].offset_b = Eigen::Vector3d(p[0], p[1], p[2]);
        if (v.size() == 3) targets_[i].vel_b = Eigen::Vector3d(v[0], v[1], v[2]);
        targets_[i].yaw_rel = yaw;
        targets_[i].yaw_rel_rate = yaw_rate_param;

        std::vector<double> ab;
        pnh_.getParam("target/" + std::to_string(i) + "/accel_b", ab);
        if (ab.size() == 3) targets_[i].accel_b = Eigen::Vector3d(ab[0], ab[1], ab[2]);
        pnh_.param<double>("target/" + std::to_string(i) + "/vel_b_horiz_max", targets_[i].vel_b_horiz_max, 0.0);
        pnh_.param<double>("target/" + std::to_string(i) + "/rel_speed_sine_amp", targets_[i].rel_speed_sine_amp, 0.0);
        pnh_.param<double>("target/" + std::to_string(i) + "/rel_speed_sine_hz", targets_[i].rel_speed_sine_hz, 0.0);
        double phase_deg = 0.0;
        pnh_.param<double>("target/" + std::to_string(i) + "/rel_speed_sine_phase_deg", phase_deg, 0.0);
        targets_[i].rel_speed_sine_phase = phase_deg * kDeg2Rad;
      }
      else
      {
        if (p.size() == 3) targets_[i].pos_w = Eigen::Vector3d(p[0], p[1], p[2]);
        if (v.size() == 3) targets_[i].vel_w = Eigen::Vector3d(v[0], v[1], v[2]);
        targets_[i].yaw_w = yaw;
        targets_[i].yaw_rate = yaw_rate_param;
      }
    }

    if (vert_angles_deg_.empty())
    {
      // fallback: 32线粗略均分（仅兜底）
      vert_angles_deg_.resize(32);
      for (int i = 0; i < 32; ++i) vert_angles_deg_[i] = -16.0 + i * (31.0 / 31.0);
    }

    base_frame_ = tfFrameCanonical(std::move(base_frame_));
    world_frame_ = tfFrameCanonical(std::move(world_frame_));
    cloud_frame_ = tfFrameCanonical(std::move(cloud_frame_));

    gps_sub_ = nh_.subscribe(gps_in_, 50, &CooperativeTargetSimulatorNode::onGps, this);
    if (!imu_in_.empty())
      imu_sub_ = nh_.subscribe(imu_in_, 200, &CooperativeTargetSimulatorNode::onImu, this);
    cloud_sub_ = nh_.subscribe(cloud_in_, 10, &CooperativeTargetSimulatorNode::onCloud, this);

    ROS_INFO("frames: global (world_frame/ENU)=%s  base=%s  cloud=%s",
             world_frame_.c_str(),
             base_frame_.c_str(),
             cloud_frame_.c_str());
    if (use_tf_world_base_)
      ROS_INFO("localization: TF lookupTransform(%s <- %s) for world<->base; debug_pose=%s",
               base_frame_.c_str(),
               world_frame_.c_str(),
               debug_pose_ ? "on" : "off");

    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(cloud_out_, 10);
    rel_state_pub_ = nh_.advertise<geometry_msgs::PoseArray>(rel_state_out_, 10);
    global_state_pub_ = nh_.advertise<geometry_msgs::PoseArray>(global_state_out_, 10);
    telemetry_pub_ = nh_.advertise<cooperative_target_simulator::CoopTargetsTelemetry>(telemetry_out_, 10);
    marker_pub_ = nh_.advertise<visualization_msgs::MarkerArray>(marker_out_, 10);
  }

private:
  void onGps(const sensor_msgs::NavSatFixConstPtr& msg)
  {
    if (!navSatFixValid(*msg)) return;

    const double lat_rad = msg->latitude * kDeg2Rad;
    const double lon_rad = msg->longitude * kDeg2Rad;
    const double alt_m = msg->altitude;

    std::lock_guard<std::mutex> lk(mutex_);
    if (!origin_.initialized)
    {
      origin_.initialized = true;
      origin_.lat0_rad = lat_rad;
      origin_.lon0_rad = lon_rad;
      origin_.alt0_m = alt_m;
      origin_.ecef0 = llaToEcef(lat_rad, lon_rad, alt_m);
      origin_.R_ecef_to_enu = ecefToEnuRotation(lat_rad, lon_rad);
    }

    const Eigen::Vector3d ecef = llaToEcef(lat_rad, lon_rad, alt_m);
    const Eigen::Vector3d enu = origin_.R_ecef_to_enu * (ecef - origin_.ecef0);
    base_pos_w_ = enu;
    last_gps_stamp_ = msg->header.stamp;
    have_gps_ = true;
  }

  void onImu(const sensor_msgs::ImuConstPtr& msg)
  {
    std::lock_guard<std::mutex> lk(mutex_);
    tf2::Quaternion q;
    tf2::fromMsg(msg->orientation, q);
    q.normalize();
    // ROS Imu.orientation 常见约定：表示 base(或imu) 在 world 中的姿态（base->world）。
    // 为了统一后续计算，我们内部存储 world->base 的旋转 q_wb。
    Eigen::Quaterniond q_in(q.w(), q.x(), q.y(), q.z());
    base_q_wb_ = imu_q_is_base_in_world_ ? q_in.conjugate() : q_in;
    have_imu_ = true;
  }

  void onCloud(const sensor_msgs::PointCloud2ConstPtr& msg)
  {
    if (!cloud_frame_.empty() && msg->header.frame_id != cloud_frame_)
    {
      ROS_WARN_THROTTLE(1.0,
                        "cloud_in frame mismatch: expected '%s', got '%s'",
                        cloud_frame_.c_str(),
                        msg->header.frame_id.c_str());
      return;
    }

    // 必须严格同步输出频率：每来一帧点云就处理一帧、用同一个 stamp 发布
    const ros::Time stamp = msg->header.stamp;

    Eigen::Vector3d base_pos_w = Eigen::Vector3d::Zero();
    Eigen::Quaterniond base_q_wb_local = Eigen::Quaterniond::Identity();
    Eigen::Matrix3d R_wb = Eigen::Matrix3d::Identity();
    bool have_world_base_pose = false;
    bool pose_uses_tf{false};
    bool tf_world_used_latest{false};
    ros::Time tf_world_stamp;

    if (use_tf_world_base_ && base_frame_ != world_frame_)
    {
      try
      {
        const TfStampLookupResult wb = lookupTfStampOrLatest(tf_buffer_, base_frame_, world_frame_, stamp);
        const geometry_msgs::TransformStamped& tf_wb = wb.tf;
        tf_world_used_latest = wb.used_latest_time;
        tf_world_stamp = tf_wb.header.stamp;
        // lookupTransform(target, source)：点从 source → target，即 p_b = R * p_w + t
        base_q_wb_local = Eigen::Quaterniond(tf_wb.transform.rotation.w,
                                             tf_wb.transform.rotation.x,
                                             tf_wb.transform.rotation.y,
                                             tf_wb.transform.rotation.z);
        base_q_wb_local.normalize();
        R_wb = base_q_wb_local.toRotationMatrix();
        const Eigen::Vector3d t(tf_wb.transform.translation.x,
                                tf_wb.transform.translation.y,
                                tf_wb.transform.translation.z);
        const Eigen::Matrix3d R_bw = R_wb.transpose();
        base_pos_w = -R_bw * t;
        have_world_base_pose = true;
        pose_uses_tf = true;
      }
      catch (const tf2::TransformException& ex)
      {
        ROS_WARN_THROTTLE(1.0, "TF %s <- %s : %s", base_frame_.c_str(), world_frame_.c_str(), ex.what());
      }
    }

    if (!have_world_base_pose)
    {
      if (use_tf_world_base_ && !tf_fallback_gps_imu_) return;
      EcefOrigin origin_copy;
      {
        std::lock_guard<std::mutex> lk(mutex_);
        origin_copy = origin_;
        base_pos_w = base_pos_w_;
        base_q_wb_local = base_q_wb_;
      }
      if (!origin_copy.initialized || !have_gps_ || (!imu_in_.empty() && !have_imu_)) return;
      R_wb = base_q_wb_local.toRotationMatrix();
      have_world_base_pose = true;
      pose_uses_tf = false;
    }

    // p_laser = R_lb * p_base + t_lb（lookupTransform(cloud, base) 为 base -> cloud）
    Eigen::Matrix3d R_lb = Eigen::Matrix3d::Identity();
    Eigen::Vector3d t_lb = Eigen::Vector3d::Zero();
    bool tf_laser_used_latest{false};
    if (base_frame_ != cloud_frame_)
    {
      try
      {
        const TfStampLookupResult lb = lookupTfStampOrLatest(tf_buffer_, cloud_frame_, base_frame_, stamp);
        tf_laser_used_latest = lb.used_latest_time;
        const geometry_msgs::TransformStamped& tf_msg = lb.tf;
        const Eigen::Quaterniond q(tf_msg.transform.rotation.w,
                                   tf_msg.transform.rotation.x,
                                   tf_msg.transform.rotation.y,
                                   tf_msg.transform.rotation.z);
        R_lb = q.normalized().toRotationMatrix();
        t_lb = Eigen::Vector3d(tf_msg.transform.translation.x,
                               tf_msg.transform.translation.y,
                               tf_msg.transform.translation.z);
      }
      catch (const tf2::TransformException& ex)
      {
        ROS_WARN_THROTTLE(1.0, "TF %s -> %s failed: %s", base_frame_.c_str(), cloud_frame_.c_str(), ex.what());
        return;
      }
    }
    const Eigen::Matrix3d R_bl = R_lb.transpose();  // laser -> base 旋转，p_base = R_bl*(p_laser - t_lb)

    // 以点云时间步进目标
    double dt = 0.0;
    if (!last_cloud_stamp_.isZero())
    {
      dt = (stamp - last_cloud_stamp_).toSec();
      if (!std::isfinite(dt) || dt < 0.0 || dt > 0.5) dt = 0.0;
    }
    last_cloud_stamp_ = stamp;
    if (std::isfinite(dt) && dt > 0.0) follow_sim_time_ += dt;

    // T_w^b：world→base 旋转 R_wb；平移由 base_pos_w（GPS/IMU 路径）或 TF 推导
    const Eigen::Matrix3d R_bw = R_wb.transpose();
    // 主车在 ENU 平面内的航向：从 +东 逆时针到前向在水平面投影角（与 yawToQuat 一致）；导航常见「相对北」见 debug_pose
    const double base_yaw_w = std::atan2(R_bw(1, 0), R_bw(0, 0));
    const double yaw_from_north = std::atan2(R_bw(0, 0), R_bw(1, 0));  // 前向相对 +北，常与 KF-GINS 航向可比

    if (debug_pose_)
    {
      ROS_INFO_THROTTLE(
          1.0,
          "[debug_pose] src=%s | TF_latest(world)=%d laser=%d | p_%s=(%.3f,%.3f,%.3f) | "
          "yaw_east_deg=%.2f yaw_north_deg=%.2f | cloud_t=%.3f tf_w_t=%.3f dt_ms=%.1f",
          pose_uses_tf ? "TF" : "GPS_FALLBACK",
          tf_world_used_latest ? 1 : 0,
          tf_laser_used_latest ? 1 : 0,
          world_frame_.c_str(),
          base_pos_w.x(),
          base_pos_w.y(),
          base_pos_w.z(),
          base_yaw_w * kRad2Deg,
          yaw_from_north * kRad2Deg,
          stamp.toSec(),
          pose_uses_tf ? tf_world_stamp.toSec() : -1.0,
          pose_uses_tf ? (stamp - tf_world_stamp).toSec() * 1000.0 : 0.0);
      if (pose_uses_tf && tf_world_used_latest)
        ROS_WARN_THROTTLE(2.0,
                          "[debug_pose] world<->base used TF latest time (not cloud stamp); check "
                          "use_sim_time / bag clock if world appears to slide vs vehicle");
      if (!pose_uses_tf && use_tf_world_base_)
        ROS_WARN_THROTTLE(2.0,
                          "[debug_pose] world<->base from GPS/IMU fallback, not /tf; set "
                          "localization/tf_fallback_gps_imu:=false or fix TF lookup");
    }

    auto worldToBase = [&](const Eigen::Vector3d& p_w) -> Eigen::Vector3d {
      return R_wb * (p_w - base_pos_w);
    };

    auto yawToQuat = [&](double yaw_rad) -> Eigen::Quaterniond {
      Eigen::AngleAxisd aa(yaw_rad, Eigen::Vector3d::UnitZ());
      return Eigen::Quaterniond(aa);
    };

    if (follow_gps_)
    {
      // GPS 跟随：相对量在车体系积分，世界坐标 = 主车位置 + 旋转后的相对位移
      for (auto& t : targets_)
        t.updateFollow(dt, follow_sim_time_, R_bw, base_pos_w, target_dist_min_, target_dist_max_);
    }
    else
    {
      for (auto& t : targets_) t.updateWorld(dt);

      // 约束目标与自车的距离在给定范围内（在 base 平面上投影后做夹紧）
      if (target_dist_max_ < target_dist_min_) std::swap(target_dist_min_, target_dist_max_);
      if (target_dist_max_ < 0.0) target_dist_max_ = 0.0;
      for (auto& t : targets_)
      {
        Eigen::Vector3d p_b = worldToBase(t.pos_w);
        const double r = std::hypot(p_b.x(), p_b.y());
        if (!std::isfinite(r) || r <= 0.0) continue;
        double r_clamped = r;
        if (r < target_dist_min_) r_clamped = target_dist_min_;
        else if (r > target_dist_max_) r_clamped = target_dist_max_;
        if (std::abs(r_clamped - r) < 1e-6) continue;

        const double scale = r_clamped / r;
        p_b.x() *= scale;
        p_b.y() *= scale;
        // z 不变
        t.pos_w = base_pos_w + R_bw * p_b;
      }
    }

    // 生成注入点：每束线 (az_i,ring) 只保留最近回波（模拟激光单次返回）；同时供束线近似遮挡使用
    std::unordered_map<BeamKey, std::pair<float, pcl::PointXYZI>, BeamKeyHash> beam_closest;
    std::unordered_map<BeamKey, float, BeamKeyHash> beam_min_range;
    pcl::PointCloud<pcl::PointXYZI>::Ptr injected(new pcl::PointCloud<pcl::PointXYZI>());
    injected->header.frame_id = cloud_frame_;
    injected->is_dense = false;

    const double halfL = 0.5 * cuboid_L_;
    const double halfW = 0.5 * cuboid_W_;
    const double halfH = 0.5 * cuboid_H_;
    const Eigen::Vector3d half(halfL, halfW, halfH);

    const double horiz_res_rad = std::max(1e-6, horiz_res_deg_ * kDeg2Rad);
    const int az_bins = static_cast<int>(std::ceil((2.0 * M_PI) / horiz_res_rad));

    for (std::size_t ti = 0; ti < targets_.size(); ++ti)
    {
      const auto& t = targets_[ti];
      const Eigen::Vector3d p_t_w = t.pos_w;
      // v_w = R_wt * v_t；follow 模式：R_wt = R_bw * R_z(yaw_rel)（车体系内相对航向）
      const Eigen::Matrix3d R_wt =
          follow_gps_
              ? (R_bw * Eigen::AngleAxisd(t.yaw_rel, Eigen::Vector3d::UnitZ()).toRotationMatrix())
              : yawToQuat(t.yaw_w).toRotationMatrix();

      const Eigen::Vector3d p_t_b = worldToBase(p_t_w);
      // v_w = R_bw * v_b = R_wt * v_t  =>  v_t = R_wt^T * R_bw * v_b
      const Eigen::Matrix3d R_tb = R_wt.transpose() * R_bw;

      // 束线索引 (az_i, ring) 在 laser_link 中定义；p_t_l 用于水平角扇区（与 d_l 一致）
      const Eigen::Vector3d p_t_l = R_lb * p_t_b + t_lb;
      const double dist_xy = std::hypot(p_t_l.x(), p_t_l.y());
      const double radius = std::hypot(halfL, halfW);
      double az_center = 0.0;
      double az_half = M_PI;
      if (dist_xy > 1e-6)
      {
        az_center = std::atan2(p_t_l.y(), p_t_l.x());
        az_half = std::asin(std::min(1.0, radius / std::max(1e-3, dist_xy)));
      }
      // 不再用 [az_i_min,az_i_max] 连续 bin：跨越 ±π 时会漏束线，导致部分目标无点云且与 marker 不符

      // 每个束线：在目标坐标系做射线-盒子求交
      for (int az_i = 0; az_i < az_bins; ++az_i)
      {
        const double az = (static_cast<double>(az_i) + 0.5) * horiz_res_rad - M_PI;
        if (!azimuthInSector(az, az_center, az_half)) continue;
        const double cos_az = std::cos(az);
        const double sin_az = std::sin(az);

        for (int ring = 0; ring < static_cast<int>(vert_angles_deg_.size()); ++ring)
        {
          const double el = vert_angles_deg_[ring] * kDeg2Rad;
          const double cos_el = std::cos(el);
          const double sin_el = std::sin(el);

          // 束线方向在雷达系 laser_link；在 base_link 下求姿态与求交，再变回 laser_link 输出
          Eigen::Vector3d d_l(cos_el * cos_az, cos_el * sin_az, sin_el);
          d_l.normalize();
          const Eigen::Vector3d d_base = R_bl * d_l;
          const Eigen::Vector3d o_base = -R_bl * t_lb;

          // 目标系下射线：o_t、d_t 为同一自由矢量从 base 表示变换到 target：v_t = R_tb * v_b
          const Eigen::Vector3d o_t = R_tb * (o_base - p_t_b);
          const Eigen::Vector3d d_t = R_tb * d_base;

          double t_hit = 0.0;
          if (!rayBoxIntersection(o_t, d_t, half, &t_hit)) continue;

          const Eigen::Vector3d hit_b = o_base + t_hit * d_base;
          const Eigen::Vector3d hit_l = R_lb * hit_b + t_lb;

          const float range = static_cast<float>(hit_l.norm());
          if (!std::isfinite(range) || range <= 0.1f) continue;

          pcl::PointXYZI pt;
          pt.x = static_cast<float>(hit_l.x());
          pt.y = static_cast<float>(hit_l.y());
          pt.z = static_cast<float>(hit_l.z());
          pt.intensity = 200.0f + static_cast<float>(ti);

          const BeamKey key{az_i, ring};
          const auto it = beam_closest.find(key);
          if (it == beam_closest.end() || range < it->second.first)
          {
            beam_closest[key] = {range, pt};
            beam_min_range[key] = range;
          }
        }
      }
    }

    injected->points.reserve(beam_closest.size());
    for (const auto& kv : beam_closest) injected->points.push_back(kv.second.second);

    // 沿单位方向 d_l 与所有目标长方体求最近遮挡距离（激光系下距离）
    auto nearestOcclusionRangeLaser = [&](const Eigen::Vector3d& d_l_unit) -> float {
      Eigen::Vector3d d_base = R_bl * d_l_unit;
      d_base.normalize();
      const Eigen::Vector3d o_base = -R_bl * t_lb;
      float best = std::numeric_limits<float>::infinity();
      for (const auto& t : targets_)
      {
        const Eigen::Vector3d p_t_b = worldToBase(t.pos_w);
        const Eigen::Matrix3d R_wt =
            follow_gps_
                ? (R_bw * Eigen::AngleAxisd(t.yaw_rel, Eigen::Vector3d::UnitZ()).toRotationMatrix())
                : yawToQuat(t.yaw_w).toRotationMatrix();
        const Eigen::Matrix3d R_tb = R_wt.transpose() * R_bw;
        const Eigen::Vector3d o_t = R_tb * (o_base - p_t_b);
        const Eigen::Vector3d d_t = R_tb * d_base;
        double t_hit = 0.0;
        if (!rayBoxIntersection(o_t, d_t, half, &t_hit)) continue;
        const Eigen::Vector3d hit_b = o_base + t_hit * d_base;
        const Eigen::Vector3d hit_l = R_lb * hit_b + t_lb;
        const float r = static_cast<float>(hit_l.norm());
        if (std::isfinite(r) && r > 0.1f && r < best) best = r;
      }
      return best;
    };

    // 输入点云转 PCL
    pcl::PointCloud<pcl::PointXYZI>::Ptr raw(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(*msg, *raw);

    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered(new pcl::PointCloud<pcl::PointXYZI>());
    filtered->header = raw->header;
    filtered->is_dense = false;
    filtered->points.reserve(raw->points.size() + injected->points.size());

    const double inv_res = 1.0 / horiz_res_rad;
    for (const auto& p : raw->points)
    {
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
      const float range = std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
      if (!std::isfinite(range) || range < 0.1f) continue;

      const double az = std::atan2(static_cast<double>(p.y), static_cast<double>(p.x));
      int az_i = static_cast<int>(std::floor((az + M_PI) * inv_res));
      if (az_i < 0) az_i = 0;
      if (az_i >= az_bins) az_i = az_bins - 1;

      // ring：用最近垂直角匹配
      const double el = std::atan2(static_cast<double>(p.z), std::hypot(static_cast<double>(p.x), static_cast<double>(p.y)));
      int ring_best = 0;
      double best = 1e9;
      for (int r = 0; r < static_cast<int>(vert_angles_deg_.size()); ++r)
      {
        const double er = vert_angles_deg_[r] * kDeg2Rad;
        const double d = std::abs(er - el);
        if (d < best)
        {
          best = d;
          ring_best = r;
        }
      }

      bool occluded = false;
      if (occlusion_use_per_point_ray_)
      {
        const Eigen::Vector3d d_unit(static_cast<double>(p.x) / static_cast<double>(range),
                                     static_cast<double>(p.y) / static_cast<double>(range),
                                     static_cast<double>(p.z) / static_cast<double>(range));
        const float r_block = nearestOcclusionRangeLaser(d_unit);
        if (std::isfinite(r_block) && static_cast<double>(range) > static_cast<double>(r_block) + range_margin_)
          occluded = true;
      }
      else
      {
        const BeamKey key{az_i, ring_best};
        const auto it = beam_min_range.find(key);
        if (it != beam_min_range.end() && range > it->second + static_cast<float>(range_margin_)) occluded = true;
      }
      if (occluded) continue;
      filtered->points.push_back(p);
    }

    // 合并注入点
    filtered->points.insert(filtered->points.end(), injected->points.begin(), injected->points.end());

    sensor_msgs::PointCloud2 out;
    pcl::toROSMsg(*filtered, out);
    out.header = msg->header;
    out.header.frame_id = cloud_frame_;
    cloud_pub_.publish(out);

    geometry_msgs::PoseArray pa;
    pa.header.stamp = out.header.stamp;
    pa.header.frame_id = base_frame_;
    pa.poses.reserve(targets_.size());

    geometry_msgs::PoseArray pa_global;
    pa_global.header.stamp = out.header.stamp;
    pa_global.header.frame_id = world_frame_;
    pa_global.poses.reserve(targets_.size());

    cooperative_target_simulator::CoopTargetsTelemetry tel;
    tel.header.stamp = out.header.stamp;
    tel.header.frame_id = base_frame_;
    tel.targets.reserve(targets_.size());

    const double base_yaw_w_now = std::atan2(R_bw(1, 0), R_bw(0, 0));

    for (const auto& t : targets_)
    {
      const Eigen::Vector3d p_b = worldToBase(t.pos_w);

      const Eigen::Matrix3d R_wt =
          follow_gps_
              ? (R_bw * Eigen::AngleAxisd(t.yaw_rel, Eigen::Vector3d::UnitZ()).toRotationMatrix())
              : yawToQuat(t.yaw_w).toRotationMatrix();

      geometry_msgs::Pose pose;
      pose.position.x = p_b.x();
      pose.position.y = p_b.y();
      pose.position.z = p_b.z();

      // follow：相对航向即车体系绕 +Z 的 yaw_rel；非 follow：平面航向差
      const double yaw_b = follow_gps_ ? wrapToPi(t.yaw_rel) : wrapToPi(t.yaw_w - base_yaw_w_now);
      const Eigen::Quaterniond q_b =
          follow_gps_ ? Eigen::Quaterniond(Eigen::AngleAxisd(t.yaw_rel, Eigen::Vector3d::UnitZ()))
                      : yawToQuat(yaw_b);
      pose.orientation = tf2::toMsg(tf2::Quaternion(q_b.x(), q_b.y(), q_b.z(), q_b.w()));
      pa.poses.push_back(pose);

      geometry_msgs::Pose pose_w;
      pose_w.position.x = t.pos_w.x();
      pose_w.position.y = t.pos_w.y();
      pose_w.position.z = t.pos_w.z();
      const Eigen::Quaterniond q_w(R_wt);
      pose_w.orientation = tf2::toMsg(tf2::Quaternion(q_w.x(), q_w.y(), q_w.z(), q_w.w()));
      pa_global.poses.push_back(pose_w);

      cooperative_target_simulator::CoopTargetTelemetry row;
      row.distance_3d = p_b.norm();
      row.distance_xy = std::hypot(p_b.x(), p_b.y());
      row.yaw_relative_rad = yaw_b;
      row.orientation_relative = pose.orientation;
      row.yaw_global_rad = t.yaw_w;
      row.position_enu.x = t.pos_w.x();
      row.position_enu.y = t.pos_w.y();
      row.position_enu.z = t.pos_w.z();
      row.orientation_global = pose_w.orientation;
      tel.targets.push_back(row);
    }

    rel_state_pub_.publish(pa);
    global_state_pub_.publish(pa_global);
    telemetry_pub_.publish(tel);

    visualization_msgs::MarkerArray ma;
    ma.markers.reserve(targets_.size() + 1 + (ego_enable_marker_ ? 1 : 0));

    if (ego_enable_marker_)
    {
      visualization_msgs::Marker ego;
      ego.header = out.header;
      ego.header.frame_id = base_frame_;
      ego.ns = "ego_vehicle";
      ego.id = 100000;
      ego.type = visualization_msgs::Marker::CUBE;
      ego.action = visualization_msgs::Marker::ADD;
      ego.pose.position.x = 0.0;
      ego.pose.position.y = 0.0;
      ego.pose.position.z = 0.0;
      ego.pose.orientation.w = 1.0;
      ego.pose.orientation.x = 0.0;
      ego.pose.orientation.y = 0.0;
      ego.pose.orientation.z = 0.0;
      ego.scale.x = ego_L_;
      ego.scale.y = ego_W_;
      ego.scale.z = ego_H_;
      ego.color.a = 0.35;
      ego.color.r = 1.0;
      ego.color.g = 0.3;
      ego.color.b = 0.0;
      ego.lifetime = ros::Duration(0.2);
      ma.markers.push_back(ego);
    }

    for (std::size_t i = 0; i < targets_.size(); ++i)
    {
      const auto& t = targets_[i];
      visualization_msgs::Marker m;
      m.header = out.header;
      m.header.frame_id = cloud_frame_;
      m.ns = "coop_targets";
      m.id = static_cast<int>(i);
      m.type = visualization_msgs::Marker::CUBE;
      m.action = visualization_msgs::Marker::ADD;

      // base_link 下目标位姿，再变到 laser_link 与点云一致
      const Eigen::Vector3d p_t_b = worldToBase(t.pos_w);
      const Eigen::Matrix3d R_wt =
          follow_gps_
              ? (R_bw * Eigen::AngleAxisd(t.yaw_rel, Eigen::Vector3d::UnitZ()).toRotationMatrix())
              : yawToQuat(t.yaw_w).toRotationMatrix();
      const Eigen::Matrix3d R_tb = R_wt.transpose() * R_bw;
      const Eigen::Matrix3d R_bt = R_tb.transpose();  // v_b = R_bt * v_t（target→body）
      const Eigen::Matrix3d R_lt = R_lb * R_bt;       // target→laser
      const Eigen::Vector3d p_t_l = R_lb * p_t_b + t_lb;
      m.pose.position.x = p_t_l.x();
      m.pose.position.y = p_t_l.y();
      m.pose.position.z = p_t_l.z();
      const Eigen::Quaterniond q_lt(R_lt);
      m.pose.orientation = tf2::toMsg(tf2::Quaternion(q_lt.x(), q_lt.y(), q_lt.z(), q_lt.w()));
      m.scale.x = cuboid_L_;
      m.scale.y = cuboid_W_;
      m.scale.z = cuboid_H_;

      // 半透明框：目标0绿色、目标1蓝色（可按需改）
      m.color.a = 0.35;
      if (i == 0)
      {
        m.color.r = 0.0;
        m.color.g = 1.0;
        m.color.b = 0.0;
      }
      else
      {
        m.color.r = 0.0;
        m.color.g = 0.4;
        m.color.b = 1.0;
      }

      m.lifetime = ros::Duration(0.2);
      ma.markers.push_back(m);
    }
    marker_pub_.publish(ma);
  }

private:
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  std::string base_frame_;
  std::string world_frame_;
  bool use_tf_world_base_{false};
  bool tf_fallback_gps_imu_{true};
  bool debug_pose_{false};
  std::string cloud_in_;
  std::string cloud_frame_;
  std::string gps_in_;
  std::string imu_in_;
  std::string cloud_out_;
  std::string rel_state_out_;
  std::string global_state_out_;
  std::string telemetry_out_;
  std::string marker_out_;

  ros::Subscriber gps_sub_;
  ros::Subscriber imu_sub_;
  ros::Subscriber cloud_sub_;

  ros::Publisher cloud_pub_;
  ros::Publisher rel_state_pub_;
  ros::Publisher global_state_pub_;
  ros::Publisher telemetry_pub_;
  ros::Publisher marker_pub_;

  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;

  std::mutex mutex_;
  EcefOrigin origin_;
  Eigen::Vector3d base_pos_w_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond base_q_wb_{Eigen::Quaterniond::Identity()};
  ros::Time last_gps_stamp_;
  bool have_gps_{false};
  bool have_imu_{false};

  std::vector<TargetState> targets_;
  ros::Time last_cloud_stamp_;
  double follow_sim_time_{0.0};  // follow 模式下用于正弦扰动等的仿真时间 (s)，按点云 dt 累加

  double cuboid_L_{4.5};
  double cuboid_W_{1.8};
  double cuboid_H_{1.5};
  double horiz_res_deg_{0.2};
  std::vector<double> vert_angles_deg_;
  double range_margin_{0.15};
  bool occlusion_use_per_point_ray_{true};
  bool imu_q_is_base_in_world_{true};
  bool follow_gps_{true};
  bool ego_enable_marker_{true};
  double ego_L_{4.8};
  double ego_W_{2.0};
  double ego_H_{1.6};
  double target_dist_min_{0.0};
  double target_dist_max_{1e9};
};

int main(int argc, char** argv)
{
  ros::init(argc, argv, "cooperative_target_simulator");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  CooperativeTargetSimulatorNode node(nh, pnh);
  ros::spin();
  return 0;
}

