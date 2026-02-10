#include <memory>
#include <vector>
#include <cmath>
#include <limits>
#include <algorithm>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "visualization_msgs/msg/marker_array.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using namespace std;
using std::placeholders::_1;

class DWAPlannerNode : public rclcpp::Node
{
public:
  DWAPlannerNode() : Node("custom_dwa_planner")
  {
    RCLCPP_INFO(this->get_logger(), "Starting Custom DWA Planner Node");

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      "/odom",
      rclcpp::SensorDataQoS(),
      bind(&DWAPlannerNode::odomCallback, this, _1));

    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan",
      rclcpp::SensorDataQoS(),
      bind(&DWAPlannerNode::scanCallback, this, _1));

    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10);

    marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
      "/dwa_trajectories", 10);

    timer_ = this->create_wall_timer(
      chrono::milliseconds(100),
      bind(&DWAPlannerNode::controlLoop, this));

    RCLCPP_INFO(this->get_logger(), "Node initialized successfully");
  }

private:
  // ===================== PARAMETERS =====================

  const double max_linear_vel_ = 0.22;
  const double max_angular_vel_ = 2.84;
  const double max_linear_accel_ = 0.5;
  const double max_angular_accel_ = 1.0;

  const double dt_ = 0.1;
  const double prediction_time_ = 2.0;

  const double v_resolution_ = 0.02;
  const double w_resolution_ = 0.2;

  const double goal_x_ = 2.0;
  const double goal_y_ = 0.0;

  const double w_goal_ = 1.0;
  const double w_obs_ = 2.0;
  const double w_smooth_ = 0.5;

  // ===================== STATE =====================

  double robot_x_ = 0.0;
  double robot_y_ = 0.0;
  double robot_yaw_ = 0.0;

  double current_v_ = 0.0;
  double current_w_ = 0.0;

  vector<float> laser_ranges_;
  double angle_min_ = 0.0;
  double angle_increment_ = 0.0;

  bool odom_received_ = false;
  bool scan_received_ = false;

  double v_min_, v_max_, w_min_, w_max_;

  // ===================== DATA STRUCTURES =====================

  struct VelocitySample
  {
    double v;
    double w;
  };

  struct TrajectoryPoint
  {
    double x;
    double y;
    double yaw;
  };

  struct Trajectory
  {
    double v;
    double w;
    vector<TrajectoryPoint> points;
  };

  vector<VelocitySample> velocity_samples_;
  vector<Trajectory> trajectories_;

  // ===================== UTILS =====================

  double clamp(double val, double min_val, double max_val)
  {
    return max(min_val, min(val, max_val));
  }

  // ===================== DWA CORE =====================

  void computeDynamicWindow()
  {
    v_min_ = max(0.0, current_v_ - max_linear_accel_ * dt_);
    v_max_ = min(max_linear_vel_, current_v_ + max_linear_accel_ * dt_);

    w_min_ = max(-max_angular_vel_, current_w_ - max_angular_accel_ * dt_);
    w_max_ = min( max_angular_vel_, current_w_ + max_angular_accel_ * dt_);
  }

  void sampleVelocities()
  {
    velocity_samples_.clear();

    for (double v = v_min_; v <= v_max_; v += v_resolution_) {
      for (double w = w_min_; w <= w_max_; w += w_resolution_) {
        velocity_samples_.push_back({v, w});
      }
    }
  }

  Trajectory simulateTrajectory(double v, double w)
  {
    Trajectory traj;
    traj.v = v;
    traj.w = w;

    double x = robot_x_;
    double y = robot_y_;
    double yaw = robot_yaw_;

    int steps = static_cast<int>(prediction_time_ / dt_);

    for (int i = 0; i < steps; ++i) {
      x += v * cos(yaw) * dt_;
      y += v * sin(yaw) * dt_;
      yaw += w * dt_;
      traj.points.push_back({x, y, yaw});
    }

    return traj;
  }

  void generateTrajectories()
  {
    trajectories_.clear();
    for (const auto & s : velocity_samples_) {
      trajectories_.push_back(simulateTrajectory(s.v, s.w));
    }
  }

  double computeGoalCost(const Trajectory & traj)
  {
    if (traj.points.empty()) return numeric_limits<double>::max();
    auto & last = traj.points.back();
    double dx = goal_x_ - last.x;
    double dy = goal_y_ - last.y;
    return sqrt(dx * dx + dy * dy);
  }

  double computeSmoothnessCost(const Trajectory & traj)
  {
    return abs(traj.w);
  }

  double computeObstacleCost(const Trajectory & traj)
  {
    double min_dist = numeric_limits<double>::max();

    for (const auto & p : traj.points) {
      double angle = atan2(p.y - robot_y_, p.x - robot_x_);
      int index = static_cast<int>((angle - angle_min_) / angle_increment_);

      if (index >= 0 && index < static_cast<int>(laser_ranges_.size())) {
        min_dist = min(min_dist, static_cast<double>(laser_ranges_[index]));
      }
    }

    if (min_dist < 0.2) {
      return numeric_limits<double>::max();
    }

    return 1.0 / min_dist;
  }

  double computeTotalCost(const Trajectory & traj)
  {
    return w_goal_   * computeGoalCost(traj)
         + w_obs_    * computeObstacleCost(traj)
         + w_smooth_ * computeSmoothnessCost(traj);
  }

  Trajectory selectBestTrajectory()
  {
    double best_cost = numeric_limits<double>::max();
    Trajectory best;

    for (const auto & traj : trajectories_) {
      double cost = computeTotalCost(traj);
      if (cost < best_cost) {
        best_cost = cost;
        best = traj;
      }
    }
    return best;
  }

  // ===================== RVIZ VIS =====================

  void publishTrajectories(const Trajectory & best)
  {
    visualization_msgs::msg::MarkerArray markers;
    int id = 0;

    for (const auto & traj : trajectories_) {
      visualization_msgs::msg::Marker m;
      m.header.frame_id = "odom";
      m.header.stamp = now();
      m.ns = "dwa_trajectories";
      m.id = id++;
      m.type = visualization_msgs::msg::Marker::LINE_STRIP;
      m.scale.x = 0.02;
      m.color.b = 1.0;
      m.color.a = 0.3;

      for (const auto & p : traj.points) {
        geometry_msgs::msg::Point pt;
        pt.x = p.x;
        pt.y = p.y;
        pt.z = 0.05;
        m.points.push_back(pt);
      }
      markers.markers.push_back(m);
    }

    visualization_msgs::msg::Marker best_m;
    best_m.header.frame_id = "odom";
    best_m.header.stamp = now();
    best_m.ns = "best_trajectory";
    best_m.id = id++;
    best_m.type = visualization_msgs::msg::Marker::LINE_STRIP;
    best_m.scale.x = 0.05;
    best_m.color.g = 1.0;
    best_m.color.a = 1.0;

    for (const auto & p : best.points) {
      geometry_msgs::msg::Point pt;
      pt.x = p.x;
      pt.y = p.y;
      pt.z = 0.1;
      best_m.points.push_back(pt);
    }

    markers.markers.push_back(best_m);
    marker_pub_->publish(markers);
  }

  // ===================== CALLBACKS =====================

  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    robot_x_ = msg->pose.pose.position.x;
    robot_y_ = msg->pose.pose.position.y;
    robot_yaw_ = tf2::getYaw(msg->pose.pose.orientation);
    current_v_ = msg->twist.twist.linear.x;
    current_w_ = msg->twist.twist.angular.z;
    odom_received_ = true;
  }

  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    laser_ranges_ = msg->ranges;
    angle_min_ = msg->angle_min;
    angle_increment_ = msg->angle_increment;
    scan_received_ = true;
  }

  void controlLoop()
  {
    if (!odom_received_ || !scan_received_) return;

    computeDynamicWindow();
    sampleVelocities();
    generateTrajectories();

    Trajectory best = selectBestTrajectory();
    publishTrajectories(best);

    geometry_msgs::msg::Twist cmd;
    if (!best.points.empty()) {
      cmd.linear.x = clamp(best.v, 0.0, max_linear_vel_);
      cmd.angular.z = clamp(best.w, -max_angular_vel_, max_angular_vel_);
    } else {
      cmd.linear.x = 0.0;
      cmd.angular.z = 0.0;
    }

    cmd_vel_pub_->publish(cmd);
  }

  // ===================== ROS =====================

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(make_shared<DWAPlannerNode>());
  rclcpp::shutdown();
  return 0;
}
