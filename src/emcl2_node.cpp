// Copyright 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-FileCopyrightText: 2022 Ryuichi Ueda ryuichiueda@gmail.com
// SPDX-License-Identifier: LGPL-3.0-or-later
//
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU Lesser General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU Lesser General Public License for more details.
//
// You should have received a copy of the GNU Lesser General Public License
// along with this program.  If not, see <https://www.gnu.org/licenses/>.
// CAUTION: Some lines came from amcl (LGPL).

#include "emcl2/emcl2_node.hpp"

#include <tf2/LinearMath/Transform.h>
#include <tf2/convert.h>
#include <tf2/time.h>
#include <tf2/utils.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/create_timer_ros.h>
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <type_traits>
#include <utility>

#include <rclcpp/node_interfaces/node_topics_interface.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include "emcl2/LikelihoodFieldMap.hpp"
#include "emcl2/OdomModel.hpp"
#include "emcl2/Pose.hpp"
#include "emcl2/Scan.hpp"

namespace emcl2
{
EMcl2Node::EMcl2Node(const rclcpp::NodeOptions & options)
: nav2_util::LifecycleNode("emcl2", "", options),
  active_(false),
  init_pf_(false),
  init_request_(false),
  initialpose_receive_(false),
  simple_reset_request_(false),
  scan_receive_(false),
  map_receive_(false)
{
        // declare ros parameters
  declareParameter();
}

EMcl2Node::~EMcl2Node()
{
  resetCommunication();
}

nav2_util::CallbackReturn EMcl2Node::on_configure(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Configuring");
  std::lock_guard<std::mutex> lifecycle_lock(tf_lifecycle_mutex_);
  std::lock_guard<std::mutex> state_lock(state_mutex_);
  initCommunication();
  initTF();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn EMcl2Node::on_activate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Activating");
  std::lock_guard<std::mutex> lock(state_mutex_);
  particlecloud_pub_->on_activate();
  particle_cloud_pub_->on_activate();
  pose_pub_->on_activate();
  alpha_pub_->on_activate();
  active_ = true;
  // Bond with the lifecycle manager so it can supervise this node.
  createBond();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn EMcl2Node::on_deactivate(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Deactivating");
  std::lock_guard<std::mutex> lock(state_mutex_);
  active_ = false;
  particlecloud_pub_->on_deactivate();
  particle_cloud_pub_->on_deactivate();
  pose_pub_->on_deactivate();
  alpha_pub_->on_deactivate();
  destroyBond();
  return nav2_util::CallbackReturn::SUCCESS;
}

nav2_util::CallbackReturn EMcl2Node::on_cleanup(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Cleaning up");
  resetCommunication();
  return nav2_util::CallbackReturn::SUCCESS;
}

void EMcl2Node::resetCommunication()
{
  std::lock_guard<std::mutex> lifecycle_lock(tf_lifecycle_mutex_);
  // Join before taking the state lock. A scan already being processed may
  // still need that lock, and the filter must outlive every TF callback.
  if (tf_thread_.joinable()) {
    stop_tf_.set_value();
    if (rclcpp::ok(get_node_base_interface()->get_context())) {
      tf_executor_->cancel();
    }
    tf_thread_.join();
  }
  tf_executor_.reset();

  std::lock_guard<std::mutex> state_lock(state_mutex_);
  active_ = false;
  tfl_.reset();
  laser_scan_filter_.reset();
  laser_scan_sub_.reset();
  tf_.reset();
  tfb_.reset();
  tf_group_.reset();
  particlecloud_pub_.reset();
  particle_cloud_pub_.reset();
  pose_pub_.reset();
  alpha_pub_.reset();
  initial_pose_sub_.reset();
  map_sub_.reset();
  global_loc_srv_.reset();
  reinit_global_loc_srv_.reset();
  nomotion_update_srv_.reset();
  set_initial_pose_srv_.reset();
  pf_.reset();
  init_pf_ = false;
  scan_receive_ = false;
  map_receive_ = false;
  initialpose_receive_ = false;
  init_request_ = false;
  simple_reset_request_ = false;
}

nav2_util::CallbackReturn EMcl2Node::on_shutdown(const rclcpp_lifecycle::State &)
{
  RCLCPP_INFO(get_logger(), "Shutting down");
  resetCommunication();
  destroyBond();
  return nav2_util::CallbackReturn::SUCCESS;
}

void EMcl2Node::declareParameter()
{
  this->declare_parameter("global_frame_id", std::string("map"));
  this->declare_parameter("footprint_frame_id", std::string("base_footprint"));
  this->declare_parameter("odom_frame_id", std::string("odom"));
  this->declare_parameter("base_frame_id", std::string("base_link"));

  this->declare_parameter("transform_tolerance", 0.2);
  this->declare_parameter("tf_broadcast", true);

  this->declare_parameter("laser_min_range", 0.0);
  this->declare_parameter("laser_max_range", 100000000.0);
  this->declare_parameter("scan_increment", 1);

  this->declare_parameter("initial_pose_x", 0.0);
  this->declare_parameter("initial_pose_y", 0.0);
  this->declare_parameter("initial_pose_a", 0.0);
  // Variances (not standard deviations) of the initial pose: m^2, m^2, rad^2.
  this->declare_parameter("initial_cov_xx", 0.0);
  this->declare_parameter("initial_cov_yy", 0.0);
  this->declare_parameter("initial_cov_aa", 0.0);

  this->declare_parameter("num_particles", 500);
  this->declare_parameter("alpha_threshold", 0.5);
  this->declare_parameter("expansion_radius_position", 0.1);
  this->declare_parameter("expansion_radius_orientation", 0.2);
  this->declare_parameter("extraction_rate", 0.1);
  this->declare_parameter("range_threshold", 0.1);
  this->declare_parameter("sensor_reset", false);
  this->declare_parameter("enable_expansion_resetting", true);
  this->declare_parameter("estimate_largest_cluster", false);
  this->declare_parameter("phantom_obstacle_robustness", false);
  this->declare_parameter("expansion_reset_escalation_count", 0);
  this->declare_parameter("reset_weight_after_resampling", true);
  this->declare_parameter("likelihood_exponent", 6.0);
  this->declare_parameter("global_localization_converged_stddev", 0.3);

  this->declare_parameter("odom_fw_dev_per_fw", 0.19);
  this->declare_parameter("odom_fw_dev_per_rot", 0.0001);
  this->declare_parameter("odom_rot_dev_per_fw", 0.13);
  this->declare_parameter("odom_rot_dev_per_rot", 0.2);

  this->declare_parameter("laser_likelihood_max_dist", 0.2);
}

void EMcl2Node::initCommunication(void)
{
  particlecloud_pub_ = create_publisher<geometry_msgs::msg::PoseArray>("particlecloud", 2);
  particle_cloud_pub_ = create_publisher<nav2_msgs::msg::ParticleCloud>("particle_cloud", 2);
  pose_pub_ = create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>("mcl_pose", 2);
  alpha_pub_ = create_publisher<std_msgs::msg::Float32>("alpha", 2);

  initial_pose_sub_ = create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
          "initialpose", 2,
          std::bind(&EMcl2Node::initialPoseReceived, this, std::placeholders::_1));
  map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          "map", rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable(),
          std::bind(&EMcl2Node::receiveMap, this, std::placeholders::_1));

  global_loc_srv_ = create_service<std_srvs::srv::Empty>(
          "global_localization",
          std::bind(&EMcl2Node::cbSimpleReset, this, std::placeholders::_1, std::placeholders::_2));
  // amcl-compatible alias for the global localization service above.
  reinit_global_loc_srv_ = create_service<std_srvs::srv::Empty>(
          "reinitialize_global_localization",
          std::bind(&EMcl2Node::cbSimpleReset, this, std::placeholders::_1, std::placeholders::_2));
  nomotion_update_srv_ = create_service<std_srvs::srv::Empty>(
          "request_nomotion_update",
          std::bind(&EMcl2Node::cbNomotionUpdate, this, std::placeholders::_1,
      std::placeholders::_2));
  set_initial_pose_srv_ = create_service<nav2_msgs::srv::SetInitialPose>(
          "set_initial_pose",
          std::bind(&EMcl2Node::cbSetInitialPose, this, std::placeholders::_1,
      std::placeholders::_2));

  this->get_parameter("global_frame_id", global_frame_id_);
  this->get_parameter("footprint_frame_id", footprint_frame_id_);
  this->get_parameter("odom_frame_id", odom_frame_id_);
  this->get_parameter("base_frame_id", base_frame_id_);

  this->get_parameter("transform_tolerance", transform_tolerance_);
  this->get_parameter("tf_broadcast", tf_broadcast_);

  // The update runs once per laser scan (see cbScan), so no periodic timer is
  // needed. Driving it from the scan keeps motionUpdate() and sensorUpdate()
  // consistent with the scan's timestamp and processes every scan exactly once.
}

void EMcl2Node::initTF(void)
{
  // Feed scans, TF updates, and wait timers through the same executor so a
  // transform arrival cannot race a pending request's insertion or timeout.
  tf_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive, false);
  rclcpp::SubscriptionOptions scan_options;
  scan_options.callback_group = tf_group_;
  laser_scan_sub_ = std::make_shared<
    message_filters::Subscriber<sensor_msgs::msg::LaserScan, rclcpp_lifecycle::LifecycleNode>>(
          this, "scan", rmw_qos_profile_sensor_data, scan_options);
  tf_ = std::make_shared<tf2_ros::Buffer>(get_clock());
  tf_->setCreateTimerInterface(
    std::make_shared<tf2_ros::CreateTimerROS>(
      get_node_base_interface(), get_node_timers_interface(), tf_group_));
  auto tf_options = tf2_ros::detail::get_default_transform_listener_sub_options();
  auto static_options = tf2_ros::detail::get_default_transform_listener_static_sub_options();
  tf_options.callback_group = tf_group_;
  static_options.callback_group = tf_group_;
  tfl_ = std::make_shared<tf2_ros::TransformListener>(
    *tf_, this, false, tf2_ros::DynamicListenerQoS(), tf2_ros::StaticListenerQoS(),
    tf_options, static_options);
  tfb_ = std::make_shared<tf2_ros::TransformBroadcaster>(shared_from_this());
  latest_tf_ = tf2::Transform::getIdentity();

  // Hold each scan until odom->base at its timestamp is available, then run the
  // update. buffer_timeout bounds how long a scan waits before it is dropped.
  laser_scan_filter_ = std::make_shared<tf2_ros::MessageFilter<sensor_msgs::msg::LaserScan>>(
          *laser_scan_sub_, *tf_, odom_frame_id_, 10, get_node_logging_interface(),
          get_node_clock_interface(), tf2::durationFromSec(transform_tolerance_));
  laser_scan_filter_->registerCallback(
          std::bind(&EMcl2Node::cbScan, this, std::placeholders::_1));

  rclcpp::ExecutorOptions executor_options;
  executor_options.context = get_node_base_interface()->get_context();
  tf_executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(executor_options);
  tf_executor_->add_callback_group(tf_group_, get_node_base_interface());
  stop_tf_ = std::promise<void>();
  tf_thread_ = std::thread(
    [executor = tf_executor_, stopped = stop_tf_.get_future()]() {
      executor->spin_until_future_complete(stopped);
    });
}

void EMcl2Node::initPF(void)
{
  std::shared_ptr<LikelihoodFieldMap> map = initMap();
  std::shared_ptr<OdomModel> om = initOdometry();

  Scan scan;
  this->get_parameter("laser_min_range", scan.range_min_);
  this->get_parameter("laser_max_range", scan.range_max_);
  this->get_parameter("scan_increment", scan.scan_increment_);

  Pose init_pose;
  this->get_parameter("initial_pose_x", init_pose.x_);
  this->get_parameter("initial_pose_y", init_pose.y_);
  this->get_parameter("initial_pose_a", init_pose.t_);

  // get_parameter() reads the out value, so start from the declared defaults
  int num_particles = 500;
  double alpha_th = 0.5;
  double ex_rad_pos = 0.1, ex_rad_ori = 0.2;
  this->get_parameter("num_particles", num_particles);
  this->get_parameter("alpha_threshold", alpha_th);
  this->get_parameter("expansion_radius_position", ex_rad_pos);
  this->get_parameter("expansion_radius_orientation", ex_rad_ori);

  double extraction_rate = 0.1, range_threshold = 0.1;
  bool sensor_reset = false;
  bool enable_expansion_resetting = true;
  this->get_parameter("extraction_rate", extraction_rate);
  this->get_parameter("range_threshold", range_threshold);
  this->get_parameter("sensor_reset", sensor_reset);
  this->get_parameter("enable_expansion_resetting", enable_expansion_resetting);

  pf_.reset(new ExpResetMcl2(
          init_pose, num_particles, scan, om, map, alpha_th, ex_rad_pos, ex_rad_ori,
          extraction_rate, range_threshold, sensor_reset, enable_expansion_resetting));

  // Spread the initial particles if a covariance is configured. All zero keeps
  // the single-point placement made by the constructor (no random numbers drawn).
  std::array<double, 9> init_cov = {};
  this->get_parameter("initial_cov_xx", init_cov[0]);
  this->get_parameter("initial_cov_yy", init_cov[4]);
  this->get_parameter("initial_cov_aa", init_cov[8]);
  if (init_cov[0] != 0.0 || init_cov[4] != 0.0 || init_cov[8] != 0.0) {
    if (!pf_->initialize(init_pose.x_, init_pose.y_, init_pose.t_, init_cov)) {
      RCLCPP_ERROR(
        get_logger(),
        "Invalid initial_cov_xx/yy/aa (%g, %g, %g): they must be finite and non-negative "
        "variances. Placing all particles at the initial pose.",
        init_cov[0], init_cov[4], init_cov[8]);
    }
  }

  bool estimate_largest_cluster = false;
  this->get_parameter("estimate_largest_cluster", estimate_largest_cluster);
  pf_->setEstimateLargestCluster(estimate_largest_cluster);

  int escalation_count = 0;
  this->get_parameter("expansion_reset_escalation_count", escalation_count);
  pf_->setExpansionResetEscalationCount(escalation_count);

  bool phantom_robust = false;
  this->get_parameter("phantom_obstacle_robustness", phantom_robust);
  pf_->setPhantomRobustness(phantom_robust);

  bool reset_weight = true;
  this->get_parameter("reset_weight_after_resampling", reset_weight);
  pf_->setResetWeightAfterResampling(reset_weight);

  double likelihood_exponent = 6.0;
  this->get_parameter("likelihood_exponent", likelihood_exponent);
  pf_->setLikelihoodExponent(likelihood_exponent);

  double global_converged_stddev = 0.3;
  this->get_parameter("global_localization_converged_stddev", global_converged_stddev);
  pf_->setGlobalLocalizationConvergedStddev(global_converged_stddev);

  init_pf_ = true;
}

std::shared_ptr<OdomModel> EMcl2Node::initOdometry(void)
{
  double ff = 0.19, fr = 0.0001, rf = 0.13, rr = 0.2;
  this->get_parameter("odom_fw_dev_per_fw", ff);
  this->get_parameter("odom_fw_dev_per_rot", fr);
  this->get_parameter("odom_rot_dev_per_fw", rf);
  this->get_parameter("odom_rot_dev_per_rot", rr);
  return std::shared_ptr<OdomModel>(new OdomModel(ff, fr, rf, rr));
}

std::shared_ptr<LikelihoodFieldMap> EMcl2Node::initMap(void)
{
  double likelihood_range = 0.2;
  this->get_parameter("laser_likelihood_max_dist", likelihood_range);

  return std::shared_ptr<LikelihoodFieldMap>(new LikelihoodFieldMap(map_, likelihood_range));
}

void EMcl2Node::receiveMap(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (!map_sub_) {
    return;
  }
  map_ = *msg;
  map_receive_ = true;
  RCLCPP_INFO(get_logger(), "Received map.");
  if (!init_pf_) {
    initPF();
  } else {
    // keep the current particle distribution; only rebuild the likelihood field
    pf_->setMap(initMap());
    RCLCPP_INFO(get_logger(), "Updated likelihood field map.");
  }
}

void EMcl2Node::cbScan(const sensor_msgs::msg::LaserScan::ConstSharedPtr msg)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (active_ && init_pf_) {
    scan_receive_ = true;
    scan_time_stamp_ = msg->header.stamp;
    scan_frame_id_ = msg->header.frame_id;
    pf_->setScan(msg);
    updateFromScan();  // run one motion + sensor update per scan
  }
}

std::array<double, 9> EMcl2Node::covarianceFromMsg(const std::array<double, 36> & c)
{
  // Row-major 6x6 over (x, y, z, roll, pitch, yaw): keep x, y and yaw.
  return {c[0], c[1], c[5], c[6], c[7], c[11], c[30], c[31], c[35]};
}

void EMcl2Node::setInitialPose(double x, double y, double t, const std::array<double, 9> & cov)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  std::array<double, 9> chol;
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(t) ||
    !Mcl::covarianceToCholesky(cov, chol))
  {
    RCLCPP_WARN(
      get_logger(),
      "Ignoring the initial pose: the pose or covariance is not finite, not symmetric, "
      "or not positive semi-definite.");
    return;
  }
  init_x_ = x;
  init_y_ = y;
  init_t_ = t;
  init_cov_ = cov;
  if (!initialpose_receive_) {
    if (scan_receive_ && map_receive_) {
      pf_->initialize(init_x_, init_y_, init_t_, init_cov_);
      initialpose_receive_ = true;
    } else {
      if (!scan_receive_) {
        RCLCPP_WARN(
                                  get_logger(),
                                  "Not yet received scan. Therefore, MCL cannot be initiated.");
      }
      if (!map_receive_) {
        RCLCPP_WARN(
                                  get_logger(),
                                  "Not yet received map. Therefore, MCL cannot be initiated.");
      }
    }
  } else {
    // Defer to updateFromScan(); it runs pf_->initialize() consistently with the update.
    init_request_ = true;
  }
}

void EMcl2Node::initialPoseReceived(
  const geometry_msgs::msg::PoseWithCovarianceStamped::ConstSharedPtr msg)
{
  RCLCPP_INFO(get_logger(), "Run receiveInitialPose");
  setInitialPose(
          msg->pose.pose.position.x, msg->pose.pose.position.y,
          tf2::getYaw(msg->pose.pose.orientation), covarianceFromMsg(msg->pose.covariance));
}

void EMcl2Node::cbSetInitialPose(
  const nav2_msgs::srv::SetInitialPose::Request::ConstSharedPtr req,
  nav2_msgs::srv::SetInitialPose::Response::SharedPtr)
{
  RCLCPP_INFO(get_logger(), "Run set_initial_pose service");
  setInitialPose(
          req->pose.pose.pose.position.x, req->pose.pose.pose.position.y,
          tf2::getYaw(req->pose.pose.pose.orientation),
          covarianceFromMsg(req->pose.pose.covariance));
}

void EMcl2Node::cbNomotionUpdate(
  const std_srvs::srv::Empty::Request::ConstSharedPtr, std_srvs::srv::Empty::Response::SharedPtr)
{
  RCLCPP_INFO(get_logger(), "Run request_nomotion_update service");
  // emcl2 already runs one update per scan, so force an extra sensor update on
  // the latest scan by clearing the sequence guard and running the loop once.
  std::lock_guard<std::mutex> lock(state_mutex_);
  if (active_ && init_pf_ && scan_receive_) {
    pf_->clearProcessedScan();
    updateFromScan();
  }
}

void EMcl2Node::loop()
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  updateFromScan();
}

void EMcl2Node::updateFromScan()
{
  if (init_pf_) {
    if (init_request_) {
      pf_->initialize(init_x_, init_y_, init_t_, init_cov_);
      init_request_ = false;
    } else if (simple_reset_request_) {
      pf_->simpleReset();
      simple_reset_request_ = false;
    }

    if (!scan_receive_) {
      RCLCPP_WARN_THROTTLE(
                          get_logger(), *get_clock(), 2000,
                          "Not yet received scan. Therefore, MCL cannot be updated.");
      return;
    }

    double x, y, t;
    if (!getOdomPose(x, y, t)) {
      RCLCPP_INFO(get_logger(), "can't get odometry info");
      return;
    }
    pf_->motionUpdate(x, y, t);

    double lx, ly, lt;
    bool inv;
    if (!getLidarPose(lx, ly, lt, inv)) {
      RCLCPP_INFO(get_logger(), "can't get lidar pose info");
      return;
    }

    pf_->sensorUpdate(lx, ly, lt, inv);

    double x_var, y_var, t_var, xy_cov, yt_cov, tx_cov;
    pf_->meanPose(x, y, t, x_var, y_var, t_var, xy_cov, yt_cov, tx_cov);

    publishOdomFrame(x, y, t);
    publishPose(x, y, t, x_var, y_var, t_var, xy_cov, yt_cov, tx_cov);
    publishParticles();

    std_msgs::msg::Float32 alpha_msg;
    alpha_msg.data = static_cast<float>(pf_->alpha_);
    alpha_pub_->publish(alpha_msg);
  } else {
    if (!scan_receive_) {
      RCLCPP_WARN(
                          get_logger(),
                          "Not yet received scan. Therefore, MCL cannot be initiated.");
    }
    if (!map_receive_) {
      RCLCPP_WARN(
                          get_logger(),
                          "Not yet received map. Therefore, MCL cannot be initiated.");
    }
  }
}

void EMcl2Node::publishPose(
  double x, double y, double t, double x_dev, double y_dev, double t_dev, double xy_cov,
  double yt_cov, double tx_cov)
{
  geometry_msgs::msg::PoseWithCovarianceStamped p;
  p.header.frame_id = global_frame_id_;
  p.header.stamp = scan_time_stamp_;
  p.pose.pose.position.x = x;
  p.pose.pose.position.y = y;
  p.pose.covariance[6 * 0 + 0] = x_dev;
  p.pose.covariance[6 * 1 + 1] = y_dev;
  p.pose.covariance[6 * 5 + 5] = t_dev;
  p.pose.covariance[6 * 0 + 1] = xy_cov;
  p.pose.covariance[6 * 1 + 0] = xy_cov;
  p.pose.covariance[6 * 0 + 5] = tx_cov;
  p.pose.covariance[6 * 5 + 0] = tx_cov;
  p.pose.covariance[6 * 1 + 5] = yt_cov;
  p.pose.covariance[6 * 5 + 1] = yt_cov;

  tf2::Quaternion q;
  q.setRPY(0, 0, t);
  tf2::convert(q, p.pose.pose.orientation);

  pose_pub_->publish(p);
}

void EMcl2Node::publishOdomFrame(double x, double y, double t)
{
  geometry_msgs::msg::PoseStamped odom_to_map;
  try {
    tf2::Quaternion q;
    q.setRPY(0, 0, t);
    tf2::Transform tmp_tf(q, tf2::Vector3(x, y, 0.0));

    geometry_msgs::msg::PoseStamped tmp_tf_stamped;
    tmp_tf_stamped.header.frame_id = footprint_frame_id_;
    tmp_tf_stamped.header.stamp = scan_time_stamp_;
    tf2::toMsg(tmp_tf.inverse(), tmp_tf_stamped.pose);

    tf_->transform(tmp_tf_stamped, odom_to_map, odom_frame_id_);
  } catch (tf2::TransformException & e) {
    RCLCPP_DEBUG(get_logger(), "Failed to subtract base to odom transform");
    return;
  }
  tf2::convert(odom_to_map.pose, latest_tf_);
  auto stamp = tf2_ros::fromMsg(scan_time_stamp_);
  tf2::TimePoint transform_expiration = stamp + tf2::durationFromSec(transform_tolerance_);

  geometry_msgs::msg::TransformStamped tmp_tf_stamped;
  tmp_tf_stamped.header.frame_id = global_frame_id_;
  tmp_tf_stamped.header.stamp = tf2_ros::toMsg(transform_expiration);
  tmp_tf_stamped.child_frame_id = odom_frame_id_;
  tf2::convert(latest_tf_.inverse(), tmp_tf_stamped.transform);

  // latest_tf_ keeps being updated; only the broadcast is skipped.
  if (tf_broadcast_) {
    tfb_->sendTransform(tmp_tf_stamped);
  }
}

void EMcl2Node::publishParticles(void)
{
  geometry_msgs::msg::PoseArray cloud_msg;
  cloud_msg.header.stamp = now();
  cloud_msg.header.frame_id = global_frame_id_;
  cloud_msg.poses.resize(pf_->particles_.size());

  // nav2_msgs/ParticleCloud carries per-particle weights and is what the nav2
  // RViz plugin subscribes to; the PoseArray is kept for backward compatibility.
  nav2_msgs::msg::ParticleCloud particle_cloud_msg;
  particle_cloud_msg.header = cloud_msg.header;
  particle_cloud_msg.particles.resize(pf_->particles_.size());

  for (size_t i = 0; i < pf_->particles_.size(); i++) {
    cloud_msg.poses[i].position.x = pf_->particles_[i].p_.x_;
    cloud_msg.poses[i].position.y = pf_->particles_[i].p_.y_;
    cloud_msg.poses[i].position.z = 0;

    tf2::Quaternion q;
    q.setRPY(0, 0, pf_->particles_[i].p_.t_);
    tf2::convert(q, cloud_msg.poses[i].orientation);

    particle_cloud_msg.particles[i].pose = cloud_msg.poses[i];
    particle_cloud_msg.particles[i].weight = pf_->particles_[i].w_;
  }
  particlecloud_pub_->publish(cloud_msg);
  particle_cloud_pub_->publish(particle_cloud_msg);
}

bool EMcl2Node::getOdomPose(double & x, double & y, double & yaw)
{
  geometry_msgs::msg::PoseStamped ident;
  ident.header.frame_id = footprint_frame_id_;
  // Look up odometry at the scan's timestamp, not at the latest available time,
  // so that motionUpdate() and sensorUpdate() operate on the same instant. Using
  // the latest odometry against an older scan offsets the two by the scan latency,
  // which shows up as the scan diverging from the map during fast rotation.
  ident.header.stamp = scan_time_stamp_;
  tf2::toMsg(tf2::Transform::getIdentity(), ident.pose);

  geometry_msgs::msg::PoseStamped odom_pose;
  try {
    this->tf_->transform(ident, odom_pose, odom_frame_id_);
  } catch (tf2::TransformException & e) {
    RCLCPP_WARN(
                  get_logger(), "Failed to compute odom pose, skipping scan (%s)", e.what());
    return false;
  }
  x = odom_pose.pose.position.x;
  y = odom_pose.pose.position.y;
  yaw = tf2::getYaw(odom_pose.pose.orientation);

  return true;
}

bool EMcl2Node::getLidarPose(double & x, double & y, double & yaw, bool & inv)
{
  geometry_msgs::msg::PoseStamped ident;
  ident.header.frame_id = scan_frame_id_;
  ident.header.stamp = rclcpp::Time(0);
  tf2::toMsg(tf2::Transform::getIdentity(), ident.pose);

  geometry_msgs::msg::PoseStamped lidar_pose;
  try {
    this->tf_->transform(ident, lidar_pose, base_frame_id_);
  } catch (tf2::TransformException & e) {
    RCLCPP_WARN(
                  get_logger(), "Failed to compute lidar pose, skipping scan (%s)", e.what());
    return false;
  }

  x = lidar_pose.pose.position.x;
  y = lidar_pose.pose.position.y;

  double roll, pitch;
  tf2::getEulerYPR(lidar_pose.pose.orientation, yaw, pitch, roll);
  inv = (fabs(pitch) > M_PI / 2 || fabs(roll) > M_PI / 2) ? true : false;

  return true;
}

void EMcl2Node::cbSimpleReset(
  const std_srvs::srv::Empty::Request::ConstSharedPtr, std_srvs::srv::Empty::Response::SharedPtr)
{
  std::lock_guard<std::mutex> lock(state_mutex_);
  simple_reset_request_ = true;
}

}  // namespace emcl2

#include "rclcpp_components/register_node_macro.hpp"

// Register the node so it can be loaded into a component container.
RCLCPP_COMPONENTS_REGISTER_NODE(emcl2::EMcl2Node)
