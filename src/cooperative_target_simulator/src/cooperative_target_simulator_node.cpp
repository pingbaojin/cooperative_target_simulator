/**
 * @file cooperative_target_simulator_node.cpp
 * @brief 协同目标点云仿真节点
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

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <mutex>
#include <unordered_map>
#include <vector>
#include <string>
#include <cmath>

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
                    double base_yaw_w,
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
    yaw_w = wrapToPi(base_yaw_w + yaw_rel);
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
    : nh_(std::move(nh)), pnh_(std::move(pnh))
  {
    pnh_.param<std::string>("base_frame", base_frame_, "fog");
    pnh_.param<std::string>("world_frame", world_frame_, "world");

    pnh_.param<std::string>("cloud_in", cloud_in_, "/lslidar_point_cloud");
    pnh_.param<std::string>("cloud_frame", cloud_frame_, "laser_link");
    pnh_.param<std::string>("gps_in", gps_in_, "/fix");
    pnh_.param<std::string>("imu_in", imu_in_, "/imu/data");

    pnh_.param<std::string>("cloud_out", cloud_out_, "/sim_coop_points");
    pnh_.param<std::string>("rel_state_out", rel_state_out_, "/coop_targets/rel_state");
    pnh_.param<std::string>("global_state_out", global_state_out_, "/coop_targets/global_state");
    pnh_.param<std::string>("marker_out", marker_out_, "/coop_targets/markers");

    pnh_.param<double>("cuboid/length", cuboid_L_, 4.5);
    pnh_.param<double>("cuboid/width", cuboid_W_, 1.8);
    pnh_.param<double>("cuboid/height", cuboid_H_, 1.5);

    pnh_.param<double>("lidar/horizontal_resolution_deg", horiz_res_deg_, 0.18);
    pnh_.getParam("lidar/vertical_angles_deg", vert_angles_deg_);

    pnh_.param<double>("occlusion/range_margin", range_margin_, 0.15);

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

    gps_sub_ = nh_.subscribe(gps_in_, 50, &CooperativeTargetSimulatorNode::onGps, this);
    imu_sub_ = nh_.subscribe(imu_in_, 200, &CooperativeTargetSimulatorNode::onImu, this);
    cloud_sub_ = nh_.subscribe(cloud_in_, 10, &CooperativeTargetSimulatorNode::onCloud, this);

    cloud_pub_ = nh_.advertise<sensor_msgs::PointCloud2>(cloud_out_, 10);
    rel_state_pub_ = nh_.advertise<geometry_msgs::PoseArray>(rel_state_out_, 10);
    global_state_pub_ = nh_.advertise<geometry_msgs::PoseArray>(global_state_out_, 10);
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
    last_imu_stamp_ = msg->header.stamp;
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
    if (msg->header.frame_id != cloud_frame_)
    {
      ROS_WARN_THROTTLE(1.0,
                        "Frame not unified: cloud frame '%s' != base_frame '%s'. "
                        "Set base_frame to cloud frame or add TF transform before this node.",
                        msg->header.frame_id.c_str(),
                        cloud_frame_.c_str());
      return;
    }

    // 必须严格同步输出频率：每来一帧点云就处理一帧、用同一个 stamp 发布
    EcefOrigin origin_copy;
    Eigen::Vector3d base_pos_w;
    Eigen::Quaterniond base_q_wb;
    {
      std::lock_guard<std::mutex> lk(mutex_);
      origin_copy = origin_;
      base_pos_w = base_pos_w_;
      base_q_wb = base_q_wb_;
    }
    if (!origin_copy.initialized || !have_gps_ || !have_imu_) return;

    const ros::Time stamp = msg->header.stamp;

    // 以点云时间步进目标
    double dt = 0.0;
    if (!last_cloud_stamp_.isZero())
    {
      dt = (stamp - last_cloud_stamp_).toSec();
      if (!std::isfinite(dt) || dt < 0.0 || dt > 0.5) dt = 0.0;
    }
    last_cloud_stamp_ = stamp;
    if (std::isfinite(dt) && dt > 0.0) follow_sim_time_ += dt;

    // 构造 T_w^b（world->base 变换）
    // 这里假设 IMU orientation 表示 base 在 world 中的姿态：q_wb（旋转 world->base）
    const Eigen::Matrix3d R_wb = base_q_wb.toRotationMatrix();
    const Eigen::Matrix3d R_bw = R_wb.transpose();
    // 主车在 ENU 平面内的航向（与 R_bw 的平面投影一致）
    const double base_yaw_w = std::atan2(R_bw(1, 0), R_bw(0, 0));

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
        t.updateFollow(dt, follow_sim_time_, R_bw, base_pos_w, base_yaw_w, target_dist_min_, target_dist_max_);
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

    // 生成注入点，同时建立每束线的目标最近距离表（用于遮挡）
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
      const Eigen::Quaterniond q_wt = yawToQuat(t.yaw_w);  // yaw-only

      // T_b^t: base->target (position in base + rotation base->target)
      const Eigen::Vector3d p_t_b = worldToBase(p_t_w);
      // R_bt = R_wb * R_wt ??? 我们有 R_wb (world->base). 目标姿态 q_wt 是 world->target (yaw).
      // 需要 base->target: R_bt = R_wt * R_bw，其中 R_bw = R_wb^{-1}
      const Eigen::Matrix3d R_wt = q_wt.toRotationMatrix();
      const Eigen::Matrix3d R_bt = R_wt * R_bw;

      // 先粗算目标在 base 下的方位范围，限制 az 扫描范围，减少计算
      const double az_center = std::atan2(p_t_b.y(), p_t_b.x());
      const double dist_xy = std::hypot(p_t_b.x(), p_t_b.y());
      const double radius = std::hypot(halfL, halfW);
      const double az_half = std::asin(std::min(1.0, radius / std::max(1e-3, dist_xy)));

      const double az_min = az_center - az_half;
      const double az_max = az_center + az_half;
      int az_i_min = static_cast<int>(std::floor((wrapToPi(az_min) + M_PI) / horiz_res_rad));
      int az_i_max = static_cast<int>(std::ceil((wrapToPi(az_max) + M_PI) / horiz_res_rad));
      if (az_i_min < 0) az_i_min = 0;
      if (az_i_max >= az_bins) az_i_max = az_bins - 1;
      if (az_i_max < az_i_min) std::swap(az_i_min, az_i_max);

      // 每个束线：在目标坐标系做射线-盒子求交
      for (int az_i = az_i_min; az_i <= az_i_max; ++az_i)
      {
        const double az = (static_cast<double>(az_i) + 0.5) * horiz_res_rad - M_PI;
        const double cos_az = std::cos(az);
        const double sin_az = std::sin(az);

        for (int ring = 0; ring < static_cast<int>(vert_angles_deg_.size()); ++ring)
        {
          const double el = vert_angles_deg_[ring] * kDeg2Rad;
          const double cos_el = std::cos(el);
          const double sin_el = std::sin(el);

          Eigen::Vector3d d_b(cos_el * cos_az, cos_el * sin_az, sin_el);
          d_b.normalize();

          // ray in target frame
          // x_t = R_bt * (x_b - p_t_b), ray: x_b = s * d_b  => x_t = (-R_bt * p_t_b) + s * (R_bt * d_b)
          const Eigen::Vector3d o_t = -R_bt * p_t_b;
          const Eigen::Vector3d d_t = R_bt * d_b;

          double t_hit = 0.0;
          if (!rayBoxIntersection(o_t, d_t, half, &t_hit)) continue;

          const Eigen::Vector3d hit_t = o_t + t_hit * d_t;
          const Eigen::Vector3d hit_b = p_t_b + R_bt.transpose() * hit_t;  // target->base: R_bt^T

          const float range = static_cast<float>(hit_b.norm());
          if (!std::isfinite(range) || range <= 0.1f) continue;

          pcl::PointXYZI pt;
          pt.x = static_cast<float>(hit_b.x());
          pt.y = static_cast<float>(hit_b.y());
          pt.z = static_cast<float>(hit_b.z());
          pt.intensity = 200.0f + static_cast<float>(ti);
          injected->points.push_back(pt);

          BeamKey key{az_i, ring};
          auto it = beam_min_range.find(key);
          if (it == beam_min_range.end() || range < it->second) beam_min_range[key] = range;
        }
      }
    }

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

      const BeamKey key{az_i, ring_best};
      const auto it = beam_min_range.find(key);
      if (it != beam_min_range.end())
      {
        if (range > it->second + static_cast<float>(range_margin_)) continue;  // 被目标遮挡：剔除
      }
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
    pa.header = out.header;
    pa.poses.reserve(targets_.size());

    for (const auto& t : targets_)
    {
      geometry_msgs::Pose pose;
      const Eigen::Vector3d p_b = worldToBase(t.pos_w);
      pose.position.x = p_b.x();
      pose.position.y = p_b.y();
      pose.position.z = p_b.z();

      // 目标相对姿态：仅 yaw（base系）
      // yaw_b = yaw_w - yaw_base(w)
      const Eigen::Matrix3d R_wb_now = base_q_wb.toRotationMatrix();
      const Eigen::Matrix3d R_bw_now = R_wb_now.transpose();  // base->world
      const double base_yaw_w = std::atan2(R_bw_now(1, 0), R_bw_now(0, 0));
      const double yaw_b = wrapToPi(t.yaw_w - base_yaw_w);
      const Eigen::Quaterniond q_b = yawToQuat(yaw_b);
      pose.orientation = tf2::toMsg(tf2::Quaternion(q_b.x(), q_b.y(), q_b.z(), q_b.w()));
      pa.poses.push_back(pose);
    }

    rel_state_pub_.publish(pa);

    // 发布目标在全局坐标系(world_frame_)下的位置和航向
    geometry_msgs::PoseArray pa_global;
    pa_global.header = out.header;
    pa_global.header.frame_id = world_frame_;
    pa_global.poses.reserve(targets_.size());
    for (const auto& t : targets_)
    {
      geometry_msgs::Pose pose_w;
      pose_w.position.x = t.pos_w.x();
      pose_w.position.y = t.pos_w.y();
      pose_w.position.z = t.pos_w.z();
      const Eigen::Quaterniond q_w = yawToQuat(t.yaw_w);
      pose_w.orientation = tf2::toMsg(tf2::Quaternion(q_w.x(), q_w.y(), q_w.z(), q_w.w()));
      pa_global.poses.push_back(pose_w);
    }
    global_state_pub_.publish(pa_global);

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

      // 与遮挡/注入一致：直接用同一套 world->target 与 world->base 关系求 base(lidar)->target
      const Eigen::Vector3d p_t_b = worldToBase(t.pos_w);
      m.pose.position.x = p_t_b.x();
      m.pose.position.y = p_t_b.y();
      m.pose.position.z = p_t_b.z();

      const Eigen::Quaterniond q_wt = yawToQuat(t.yaw_w);  // world->target
      const Eigen::Matrix3d R_wt = q_wt.toRotationMatrix();
      const Eigen::Matrix3d R_bt = R_wt * R_bw;            // base(lidar)->target
      const Eigen::Matrix3d R_tb = R_bt.transpose();       // target->base (用于Marker pose朝向)
      const Eigen::Quaterniond q_tb(R_tb);
      m.pose.orientation = tf2::toMsg(tf2::Quaternion(q_tb.x(), q_tb.y(), q_tb.z(), q_tb.w()));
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
  std::string cloud_in_;
  std::string cloud_frame_;
  std::string gps_in_;
  std::string imu_in_;
  std::string cloud_out_;
  std::string rel_state_out_;
  std::string global_state_out_;
  std::string marker_out_;

  ros::Subscriber gps_sub_;
  ros::Subscriber imu_sub_;
  ros::Subscriber cloud_sub_;

  ros::Publisher cloud_pub_;
  ros::Publisher rel_state_pub_;
  ros::Publisher global_state_pub_;
  ros::Publisher marker_pub_;

  std::mutex mutex_;
  EcefOrigin origin_;
  Eigen::Vector3d base_pos_w_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond base_q_wb_{Eigen::Quaterniond::Identity()};
  ros::Time last_gps_stamp_;
  ros::Time last_imu_stamp_;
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

