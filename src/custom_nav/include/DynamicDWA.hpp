#ifndef DYNAMICDWA_HPP_
#define DYNAMICDWA_HPP_

#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <utility>
#include <vector>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_core/controller.hpp"
#include "nav2_core/goal_checker.hpp"
#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav_msgs/msg/path.hpp"
#include "obstacle_detector/msg/obstacles.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "rclcpp_lifecycle/lifecycle_publisher.hpp"
#include "tf2_ros/buffer.h"

namespace custom_DWA_dynamic
{

struct SimPose
{
  double x, y, theta;
  double v, w;
  double t;
};

struct Trajectory
{
  double v_target = 0.0;
  double w_target = 0.0;
  std::vector<SimPose> poses;
  double cost=0.0;
};

class Dynamic_DWA : public nav2_core::Controller
{
public:
  Dynamic_DWA() = default;
  ~Dynamic_DWA() override = default;

  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;
  void activate() override;
  void deactivate() override;
  void setPlan(const nav_msgs::msg::Path & path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker) override;

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

  // Called by controller_server when a navigation task ends (succeeded, failed or canceled)
  void reset() override;

protected:
  static constexpr double kRejected = -std::numeric_limits<double>::infinity();

  // prunes the  global_plan_
  void transformGlobalPlan(const geometry_msgs::msg::PoseStamped & pose);

  // angular velocity for turning in place
  double rotateToGoal(
    const geometry_msgs::msg::PoseStamped & pose, double current_w,
    double yaw_tolerance) const;

  // shortest distance from (x, y) to the local plan polyline
  double distanceToLocalPlan(double x, double y) const;

  // highest linear velocity at which neither wheel exceeds max_linear_vel while turning at w
  double maxFeasibleLinearVel(double w) const;

  Trajectory simulateTrajectory(
    double x0, double y0, double th0,
    double v0, double w0,
    double v_target, double w_target) const;

  std::vector<Trajectory> generateTrajectories(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity) const;

  // scoring functions each one is multiplied by its weight parameter.
   void Path_dist_bonus( Trajectory & traj) const;
   void Front_to_path_dist_bonus( Trajectory & traj) const;
   void Goal_dist_bonus( Trajectory & traj) const;
   void Front_to_goal_dist_bonus( Trajectory & traj) const;
   void Linear_vel_bonus( Trajectory & traj) const;
   void Oscilation_penalty( Trajectory & traj) const;
   void Backwards_vel_penalty( Trajectory & traj) const;
  // these outright reject trajectories
   void Static_object_penalty( Trajectory & traj,nav2_costmap_2d::Costmap2D * costmap) const;
   void Dynamic_object_penalty( Trajectory & traj) const;
  // a bunch of declarations
  obstacle_detector::msg::Obstacles::SharedPtr getObstacles();

  rclcpp_lifecycle::LifecycleNode::WeakPtr node_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::string plugin_name_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  rclcpp::Logger logger_ {rclcpp::get_logger("Dynamic_DWA")};
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::Subscription<obstacle_detector::msg::Obstacles>::SharedPtr obstacles_sub_;
  obstacle_detector::msg::Obstacles::SharedPtr current_obst_;
  std::mutex obst_mutex_;

  std::shared_ptr<rclcpp_lifecycle::LifecyclePublisher<nav_msgs::msg::Path>> global_pub_;
  //param defaults
  double max_linear_vel_ {1.0};
  double min_linear_vel_ {0.0};
  double max_angular_vel_ {1.0};
  double max_linear_accel_ {3.0};
  double max_angular_accel_ {2.8};
  double robot_k_wheel_distance_ {0.48};

  double time_delta_ {0.01};
  double vel_sim_time_ {1.5};
  int v_samples_ {11};
  int w_samples_ {21};

  bool use_dynamic_ {true};
  double robot_radius_ {0.35};
  double forward_point_distance_ {0.35};
  double transform_tolerance_ {0.1};
  std::string obstacles_topic_ {"tracked_obstacles"};

  double path_dist_weight_ {1.0};
  double path_align_weight_ {1.0};
  double goal_dist_weight_ {1.0};
  double goal_align_weight_ {1.0};
  double velocity_weight_ {2.0};
  double static_obstacle_weight_ {1.0};
  double dynamic_obstacle_weight_ {1.0};
  double oscillation_weight_ {1.0};
  double backward_vel_weight_ {1.0};
  double wrong_position_penalty_ {1.0};

  double oscillation_w_threshold_ {0.05};
  double goal_approach_dist_ {1.0};
  double local_goal_lookahead_ {0.0};
  double dynamic_speed_threshold_ {0.12};
  double dynamic_collision_margin_ {0.1};
  double dynamic_influence_dist_ {0.8};
  double rotate_to_goal_gain_ {1.5};


  double control_period_ {0.05};

  nav_msgs::msg::Path global_plan_;
  nav_msgs::msg::Path local_plan_;
  std::vector<std::pair<double, double>> local_plan_xy_;
  bool has_path_ {false};
  geometry_msgs::msg::PoseStamped goal_;
  double goal_dist_ {0.0};
  double local_goal_x_ {0.0};
  double local_goal_y_ {0.0};
  double goal_align_x_ {0.0};
  double goal_align_y_ {0.0};
  bool align_enabled_ {true};
  double velocity_scale_ {1.0};
  double current_w_ {0.0};
  double last_w_ {0.0};
  bool rotating_to_goal_ {false};
  obstacle_detector::msg::Obstacles::SharedPtr obstacles_;
};

}  // namespace custom_DWA_dynamic

#endif  // DYNAMICDWA_HPP_
