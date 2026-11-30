#include <algorithm>
#include <cmath>
#include <iterator>

#include "../include/DynamicDWA.hpp"
#include "nav2_core/controller_exceptions.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav2_util/node_utils.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

using nav2_util::declare_parameter_if_not_declared;
using nav2_util::geometry_utils::euclidean_distance;

namespace custom_DWA_dynamic
{

namespace
{

double normalizeAngle(double angle)
{
  return std::atan2(std::sin(angle), std::cos(angle));
}

double stepToward(double current, double target, double max_change)
{
  if (target > current) {
    return std::min(target, current + max_change);
  }
  return std::max(target, current - max_change);
}

}  // namespace

void Dynamic_DWA::configure(
  const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
  std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("Unable to lock node!");
  }

  costmap_ros_ = costmap_ros;
  tf_ = tf;
 //declaration of paramters
  auto param = [&](const std::string & param_name, auto & value) {
      declare_parameter_if_not_declared(
        node, name + "." + param_name, rclcpp::ParameterValue(value));
      node->get_parameter(name + "." + param_name, value);
    };

  param("max_linear_vel", max_linear_vel_);
  param("min_linear_vel", min_linear_vel_);
  param("max_angular_vel", max_angular_vel_);
  param("max_linear_accel", max_linear_accel_);
  param("max_angular_accel", max_angular_accel_);
  param("robot_k_wheel_distance", robot_k_wheel_distance_);

  param("time_delta", time_delta_);
  param("vel_sim_time", vel_sim_time_);
  param("v_samples", v_samples_);
  param("w_samples", w_samples_);

  param("use_dynamic", use_dynamic_);
  param("robot_radius", robot_radius_);
  forward_point_distance_ = robot_radius_;
  param("forward_point_distance", forward_point_distance_);
  param("transform_tolerance", transform_tolerance_);
  std::string obstacles_topic = "tracked_obstacles";
  param("obstacles_topic", obstacles_topic);

  param("path_dist_weight", path_dist_weight_);
  param("path_align_weight", path_align_weight_);
  param("goal_dist_weight", goal_dist_weight_);
  param("goal_align_weight", goal_align_weight_);
  param("velocity_weight", velocity_weight_);
  param("static_obstacle_weight", static_obstacle_weight_);
  param("dynamic_obstacle_weight", dynamic_obstacle_weight_);
  param("oscillation_weight", oscillation_weight_);
  param("backward_vel_weight", backward_vel_weight_);

  param("oscillation_w_threshold", oscillation_w_threshold_);
  param("goal_approach_dist", goal_approach_dist_);
  param("local_goal_lookahead", local_goal_lookahead_);
  param("dynamic_speed_threshold", dynamic_speed_threshold_);
  param("dynamic_collision_margin", dynamic_collision_margin_);
  param("dynamic_influence_dist", dynamic_influence_dist_);
  param("rotate_to_goal_gain", rotate_to_goal_gain_);

  if (time_delta_ <= 0.0 || vel_sim_time_ <= 0.0 || v_samples_ < 1 || w_samples_ < 1) {
    throw nav2_core::ControllerException(
            "Dynamic_DWA: time_delta, vel_sim_time, v_samples and w_samples must be positive");
  }

  double controller_frequency = 20.0;
  node->get_parameter("controller_frequency", controller_frequency);
  control_period_ = controller_frequency > 0.0 ? 1.0 / controller_frequency : 0.05;

  obstacles_sub_ = node->create_subscription<obstacle_detector::msg::Obstacles>(
    obstacles_topic, rclcpp::SensorDataQoS(),
    [this](obstacle_detector::msg::Obstacles::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(obst_mutex_);
      current_obst_ = msg;
    });
}
 // Nav2 controller plugin methods
obstacle_detector::msg::Obstacles::SharedPtr Dynamic_DWA::getObstacles()
{

  std::lock_guard<std::mutex> lock(obst_mutex_);
  return current_obst_;
}

void Dynamic_DWA::cleanup()
{
  obstacles_sub_.reset();
  std::lock_guard<std::mutex> lock(obst_mutex_);
  current_obst_.reset();
}

void Dynamic_DWA::activate()
{
}

void Dynamic_DWA::deactivate()
{
}

void Dynamic_DWA::setSpeedLimit(const double &, const bool &)
{
}

void Dynamic_DWA::setPlan(const nav_msgs::msg::Path & path)
{
  if (global_plan_.poses.empty() || path.poses.empty() ||
    euclidean_distance(global_plan_.poses.back(), path.poses.back()) > 0.01)
  {
    rotating_to_goal_ = false;
  }
  global_plan_ = path;
}

void Dynamic_DWA::reset()
{
  global_plan_.poses.clear();
  rotating_to_goal_ = false;
}

geometry_msgs::msg::TwistStamped Dynamic_DWA::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * goal_checker)
{
  transformGlobalPlan(pose);
  if (use_dynamic_) {
    obstacles_ = getObstacles();
    if (obstacles_ && !obstacles_->header.frame_id.empty() &&
      obstacles_->header.frame_id != costmap_ros_->getGlobalFrameID())
    {
      //expects both obstacles and local costmap to be in the same frame
      throw nav2_core::ControllerTFError(
              "Dynamic_DWA: obstacles are in frame '" + obstacles_->header.frame_id +
              "' but must be in the local costmap frame '" +
              costmap_ros_->getGlobalFrameID() + "'");
    }
  }
  current_w_ = velocity.angular.z;

  geometry_msgs::msg::TwistStamped cmd_vel;

  double xy_tolerance = 0.25;
  double yaw_tolerance = 0.25;
  if (goal_checker) {
    geometry_msgs::msg::Pose pose_tolerance;
    geometry_msgs::msg::Twist vel_tolerance;
    if (goal_checker->getTolerances(pose_tolerance, vel_tolerance)) {
      if (pose_tolerance.position.x > 0.0) {
        xy_tolerance = pose_tolerance.position.x;
      }
      yaw_tolerance = std::abs(tf2::getYaw(pose_tolerance.orientation));
    }
  }

  if (goal_dist_ <= xy_tolerance) {
    rotating_to_goal_ = true;
  } else if (goal_dist_ > 2.0 * xy_tolerance) {
    rotating_to_goal_ = false;
  }
  if (rotating_to_goal_) {
    cmd_vel.twist.angular.z = rotateToGoal(pose, velocity.angular.z, yaw_tolerance);
    return cmd_vel;
  }

  const std::vector<Trajectory> trajectories = generateTrajectories(pose, velocity);

  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  //mutex black magic
  std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> lock(*(costmap->getMutex()));

  const Trajectory * best_traj = nullptr;
  double best_score = kRejected;

  for (const Trajectory & traj : trajectories) {
    const double static_score = Static_object_penalty(traj);
    if (static_score == kRejected) {
      continue;
    }
    double dynamic_score = 0.0;
    if (use_dynamic_) {
      dynamic_score = Dynamic_object_penalty(traj);
      if (dynamic_score == kRejected) {
        continue;
      }
    }
    //scoring functions look at their definitions if you want to know how they work
    double score = static_obstacle_weight_ * static_score +
      dynamic_obstacle_weight_ * dynamic_score;
    //enables DWA to work without a global plan (I don't know why I thought this would be a useful function to have)
    if (has_path_) {
      score += path_dist_weight_ * Path_dist_bonus(traj);
      if (align_enabled_) {
        score += path_align_weight_ * Front_to_path_dist_bonus(traj);
      }
    }
    score += goal_dist_weight_ * Goal_dist_bonus(traj);
    if (align_enabled_) {
      score += goal_align_weight_ * Front_to_goal_dist_bonus(traj);
    }
    score += velocity_scale_ * velocity_weight_ * Linear_vel_bonus(traj);
    score += backward_vel_weight_ * Backwards_vel_penalty(traj);
    score += oscillation_weight_ * Oscilation_penalty(traj);

    if (score > best_score) {
      best_score = score;
      best_traj = &traj;
    }
  }
  //more mutex black magic
  lock.unlock();
  //stops the DWA from colliding with obstacles
  if (best_traj == nullptr) {
    throw nav2_core::NoValidControl("Dynamic_DWA: every sampled trajectory collides");
  }

  const size_t step = std::min(
    best_traj->poses.size() - 1,
    static_cast<size_t>(std::max(1L, std::lround(control_period_ / time_delta_))));
  cmd_vel.twist.linear.x = best_traj->poses[step].v;
  cmd_vel.twist.angular.z = best_traj->poses[step].w;
  return cmd_vel;
}

void Dynamic_DWA::transformGlobalPlan(
  const geometry_msgs::msg::PoseStamped & pose)
{
  if (global_plan_.poses.empty()) {
    throw nav2_core::InvalidPath("Dynamic_DWA: no plan received");
  }

  const std::string & costmap_frame = costmap_ros_->getGlobalFrameID();
  std::string plan_frame = global_plan_.header.frame_id;
  if (plan_frame.empty()) {
    plan_frame = global_plan_.poses.front().header.frame_id;
  }
  if (plan_frame.empty()) {
    plan_frame = costmap_frame;
  }
  //rejects impossible transforms
  geometry_msgs::msg::TransformStamped plan_to_costmap;
  try {
    plan_to_costmap = tf_->lookupTransform(
      costmap_frame, plan_frame, tf2::TimePointZero,
      tf2::durationFromSec(transform_tolerance_));
  } catch (const tf2::TransformException & ex) {
    throw nav2_core::ControllerTFError(
            "Dynamic_DWA: cannot transform the plan from " + plan_frame + " to " +
            costmap_frame + ": " + ex.what());
  }

  auto toCostmapFrame = [&](const geometry_msgs::msg::PoseStamped & in) {
      geometry_msgs::msg::PoseStamped out;
      tf2::doTransform(in, out, plan_to_costmap);
      return out;
    };

  const double robot_x = pose.pose.position.x;
  const double robot_y = pose.pose.position.y;
  auto distToRobot = [&](const geometry_msgs::msg::PoseStamped & ps) {
      const geometry_msgs::msg::PoseStamped p = toCostmapFrame(ps);
      return std::hypot(p.pose.position.x - robot_x, p.pose.position.y - robot_y);
    };

  // plan points further away than half the local costmap size are outside of it gets funny if the costmap is small
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();
  const double window_radius =
    std::min(costmap->getSizeInCellsX(), costmap->getSizeInCellsY()) *
    costmap->getResolution() / 2.0;

  // plosest pose on the plan to the robot
  const auto begin = global_plan_.poses.begin();
  auto search_end = std::next(begin);
  double path_length = 0.0;
  for (auto it = std::next(begin); it != global_plan_.poses.end(); ++it) {
    path_length += euclidean_distance(*std::prev(it), *it);
    search_end = std::next(it);
    if (path_length > window_radius) {
      break;
    }
  }
  const auto closest = nav2_util::geometry_utils::min_by(begin, search_end, distToRobot);
  const bool near_plan = distToRobot(*closest) <= window_radius;

  //  the first pose that is outside the local costmap
  local_plan_xy_.clear();
  if (near_plan) {
    auto window_end = std::find_if(
      closest, global_plan_.poses.end(),
      [&](const geometry_msgs::msg::PoseStamped & ps) {return distToRobot(ps) > window_radius;});
    if (window_end != global_plan_.poses.end()) {
      ++window_end;
    }
    for (auto it = closest; it != window_end; ++it) {
      const geometry_msgs::msg::PoseStamped p = toCostmapFrame(*it);
      local_plan_xy_.emplace_back(p.pose.position.x, p.pose.position.y);
    }
  }
  goal_ = toCostmapFrame(global_plan_.poses.back());

  // drops the part of the plan the robot has already passed
  if (near_plan) {
    global_plan_.poses.erase(begin, closest);
  }

  has_path_ = local_plan_xy_.size() >= 2;

  size_t local_goal_index = local_plan_xy_.empty() ? 0 : local_plan_xy_.size() - 1;
  if (local_goal_lookahead_ > 0.0) {
    for (size_t i = 1; i < local_plan_xy_.size(); ++i) {
      const auto & p = local_plan_xy_[i];
      if (std::hypot(p.first - robot_x, p.second - robot_y) > local_goal_lookahead_) {
        local_goal_index = i;
        break;
      }
    }
  }
  local_goal_x_ = has_path_ ? local_plan_xy_[local_goal_index].first : goal_.pose.position.x;
  local_goal_y_ = has_path_ ? local_plan_xy_[local_goal_index].second : goal_.pose.position.y;
  const double heading_to_goal = std::atan2(local_goal_y_ - robot_y, local_goal_x_ - robot_x);
  goal_align_x_ = local_goal_x_ + forward_point_distance_ * std::cos(heading_to_goal);
  goal_align_y_ = local_goal_y_ + forward_point_distance_ * std::sin(heading_to_goal);

  goal_dist_ = std::hypot(goal_.pose.position.x - robot_x, goal_.pose.position.y - robot_y);
  align_enabled_ = goal_dist_ > forward_point_distance_;
  velocity_scale_ = goal_approach_dist_ > 0.0 ?
    std::clamp(goal_dist_ / goal_approach_dist_, 0.0, 1.0) : 1.0;
}

double Dynamic_DWA::rotateToGoal(
  const geometry_msgs::msg::PoseStamped & pose, double current_w,
  double yaw_tolerance) const
{
  const double yaw_error = normalizeAngle(
    tf2::getYaw(goal_.pose.orientation) - tf2::getYaw(pose.pose.orientation));
  if (std::abs(yaw_error) <= yaw_tolerance) {
    return 0.0;
  }

  const double speed = std::min(
    {max_angular_vel_,
      rotate_to_goal_gain_ * std::abs(yaw_error),
      std::sqrt(2.0 * max_angular_accel_ * std::abs(yaw_error))});
  return stepToward(
    current_w, std::copysign(speed, yaw_error), max_angular_accel_ * control_period_);
}

double Dynamic_DWA::maxFeasibleLinearVel(double w) const
{
  // neither wheel may exceed the maximum linear vel
  return max_linear_vel_ - std::abs(w) * robot_k_wheel_distance_ / 2.0;
}

Trajectory Dynamic_DWA::simulateTrajectory(
  double x0, double y0, double th0,
  double v0, double w0,
  double v_target, double w_target) const
{
  Trajectory traj;

  const int steps = static_cast<int>(std::ceil(vel_sim_time_ / time_delta_));
  traj.poses.reserve(steps + 1);   // one allocation per trajectory

  double x = x0, y = y0, th = th0, v = v0, w = w0;
  traj.poses.push_back({x, y, th, v, w, 0.0});

  for (int i = 1; i <= steps; ++i) {
    //  velocity for this step, limited by acceleration
    v = stepToward(v, v_target, max_linear_accel_ * time_delta_);
    w = stepToward(w, w_target, max_angular_accel_ * time_delta_);

    const double th_mid = th + 0.5 * w * time_delta_;
    x += v * std::cos(th_mid) * time_delta_;
    y += v * std::sin(th_mid) * time_delta_;
    th += w * time_delta_;

    traj.poses.push_back({x, y, th, v, w, i * time_delta_});
  }
  return traj;
}

std::vector<Trajectory> Dynamic_DWA::generateTrajectories(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity) const
{
  // generates trajectories relative to odom
  const double x0 = pose.pose.position.x;
  const double y0 = pose.pose.position.y;
  const double th0 = tf2::getYaw(pose.pose.orientation);
  const double v0 = velocity.linear.x;
  const double w0 = velocity.angular.z;

  double v_lo = std::max(min_linear_vel_, v0 - max_linear_accel_ * vel_sim_time_);
  const double v_hi = std::min(max_linear_vel_, v0 + max_linear_accel_ * vel_sim_time_);
  double w_lo = std::max(-max_angular_vel_, w0 - max_angular_accel_ * vel_sim_time_);
  const double w_hi = std::min(max_angular_vel_, w0 + max_angular_accel_ * vel_sim_time_);
  v_lo = std::min(v_lo, v_hi);
  w_lo = std::min(w_lo, w_hi);

  auto sample = [](double lo, double hi, int n, int i) {
      return (n <= 1) ? lo : lo + (hi - lo) * i / (n - 1);
    };

  std::vector<Trajectory> trajectories;
  trajectories.reserve(static_cast<size_t>(v_samples_) * w_samples_);

  for (int j = 0; j < w_samples_; ++j) {
    const double w = sample(w_lo, w_hi, w_samples_, j);
    const double v_wheel_max = maxFeasibleLinearVel(w);
    const double v_lo_w = std::max(v_lo, -v_wheel_max);
    const double v_hi_w = std::min(v_hi, v_wheel_max);
    if (v_lo_w > v_hi_w) {
      continue;   //removes commands the wheels can't physically produce
    }
    const int n = (v_hi_w > v_lo_w) ? v_samples_ : 1;
    for (int i = 0; i < n; ++i) {
      const double v = sample(v_lo_w, v_hi_w, n, i);
      trajectories.push_back(simulateTrajectory(x0, y0, th0, v0, w0, v, w));
    }
  }
  return trajectories;
}

double Dynamic_DWA::distanceToLocalPlan(double x, double y) const
{
  double best = std::numeric_limits<double>::max();
  for (size_t i = 0; i + 1 < local_plan_xy_.size(); ++i) {
    const auto & a = local_plan_xy_[i];
    const auto & b = local_plan_xy_[i + 1];
    const double dx = b.first - a.first;
    const double dy = b.second - a.second;
    const double len_sq = dx * dx + dy * dy;
    double t = 0.0;
    if (len_sq > 0.0) {
      t = std::clamp(((x - a.first) * dx + (y - a.second) * dy) / len_sq, 0.0, 1.0);
    }
    best = std::min(best, std::hypot(x - (a.first + t * dx), y - (a.second + t * dy)));
  }
  return best;
}

//grades trajectories on how far away they end up from the plan.
double Dynamic_DWA::Path_dist_bonus(const Trajectory & traj) const
{
  const SimPose & end = traj.poses.back();
  return -distanceToLocalPlan(end.x, end.y);
}

//checks whether the robots front ends near the path
double Dynamic_DWA::Front_to_path_dist_bonus(const Trajectory & traj) const
{
  const SimPose & end = traj.poses.back();
  return -distanceToLocalPlan(
    end.x + forward_point_distance_ * std::cos(end.theta),
    end.y + forward_point_distance_ * std::sin(end.theta));
}

//Penalizes trajectories that stray from the goal_pose
double Dynamic_DWA::Goal_dist_bonus(const Trajectory & traj) const
{
  const SimPose & end = traj.poses.back();
  return -std::hypot(local_goal_x_ - end.x, local_goal_y_ - end.y);
}

// Penalizes trajectories that face away from the goal
double Dynamic_DWA::Front_to_goal_dist_bonus(const Trajectory & traj) const
{
  const SimPose & end = traj.poses.back();
  return -std::hypot(
    goal_align_x_ - (end.x + forward_point_distance_ * std::cos(end.theta)),
    goal_align_y_ - (end.y + forward_point_distance_ * std::sin(end.theta)));
}

//prefers trajectories that end with higher linear vel
double Dynamic_DWA::Linear_vel_bonus(const Trajectory & traj) const
{
  return traj.poses.back().v;
}

//prefers trajectories that do not go against the current trajectory
double Dynamic_DWA::Oscilation_penalty(const Trajectory & traj) const
{
  //compares the traj end angular vel to the current angular vel and if they go in opposite ways penalize them
  const double end_w = traj.poses.back().w;
  const bool turning_now = std::abs(current_w_) > oscillation_w_threshold_;
  const bool turning_later = std::abs(end_w) > oscillation_w_threshold_;
  if (turning_now && turning_later && ((current_w_ > 0.0) != (end_w > 0.0))) {
    return -1.0;
  }
  return 0.0;
}

//discards trajectories that intersect with static obstacles
double Dynamic_DWA::Static_object_penalty(const Trajectory & traj) const
{
  nav2_costmap_2d::Costmap2D * costmap = costmap_ros_->getCostmap();

  unsigned char max_cost = nav2_costmap_2d::FREE_SPACE;
  unsigned int last_mx = std::numeric_limits<unsigned int>::max();
  unsigned int last_my = std::numeric_limits<unsigned int>::max();

  for (size_t i = 1; i < traj.poses.size(); ++i) {
    const SimPose & pose = traj.poses[i];

    unsigned int mx, my;
    if (!costmap->worldToMap(pose.x, pose.y, mx, my)) {
      return kRejected;
    }
    if (mx == last_mx && my == last_my) {
      continue;
    }
    last_mx = mx;
    last_my = my;

    unsigned char cost = costmap->getCost(mx, my);
    if (cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
      cost == nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE)
    {
      return kRejected;
    }
    if (cost == nav2_costmap_2d::NO_INFORMATION) {
      cost = nav2_costmap_2d::MAX_NON_OBSTACLE;
    }
    max_cost = std::max(max_cost, cost);
  }

  return -static_cast<double>(max_cost) / nav2_costmap_2d::MAX_NON_OBSTACLE;
}

//discards trajectories that intersect with objects from obstacle detector
double Dynamic_DWA::Dynamic_object_penalty(const Trajectory & traj) const
{
  if (!obstacles_) {
    return 0.0;
  }
  const double soft_band = dynamic_influence_dist_ - dynamic_collision_margin_;
  double worst = 0.0;

  const SimPose & start = traj.poses.front();

  // for proper functioning it is recommended for  dynamic objects to be published relative to odom
  for (const auto & obst : obstacles_->circles) {
    //filters only dynamic obstacles
    if (std::hypot(obst.velocity.x, obst.velocity.y) <= dynamic_speed_threshold_) {
      continue;
    }
    const double clearance_now =
      std::hypot(start.x - obst.center.x, start.y - obst.center.y) -
      obst.true_radius - robot_radius_;
    const bool already_too_close = clearance_now <= dynamic_collision_margin_;

    for (size_t i = 1; i < traj.poses.size(); ++i) {
      const SimPose & pose = traj.poses[i];
      const double ox = obst.center.x + obst.velocity.x * pose.t;
      const double oy = obst.center.y + obst.velocity.y * pose.t;

      const double clearance =
        std::hypot(pose.x - ox, pose.y - oy) - obst.true_radius - robot_radius_;
      if (clearance <= dynamic_collision_margin_) {
        if (!already_too_close || clearance < clearance_now) {
          return kRejected;
        }
        worst = std::max(worst, 1.0);
        continue;
      }
      if (soft_band > 0.0 && clearance < dynamic_influence_dist_) {
        worst = std::max(worst, (dynamic_influence_dist_ - clearance) / soft_band);
      }
    }
  }
  return -worst;
}
double Dynamic_DWA::Backwards_vel_penalty(const Trajectory & traj) const
{
  double reverse_sum = 0.0;
  for (const SimPose & p : traj.poses) {
    if (p.v < 0.0) {
      reverse_sum += -p.v;
    }
  }
  return -reverse_sum / static_cast<double>(traj.poses.size());
}
}  // namespace custom_DWA_dynamic

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(custom_DWA_dynamic::Dynamic_DWA, nav2_core::Controller)