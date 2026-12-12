#include "../include/DynamicCostmap.hpp"

#include <algorithm>
#include <cmath>
#include <string>

#include "nav2_costmap_2d/cost_values.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace custom_cosmap_dynamic_layer
{

void DynamicLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error{"Failed to lock node"};
  }

  declareParameter("enabled", rclcpp::ParameterValue(true));
  declareParameter("obstacles_topic", rclcpp::ParameterValue(std::string("/tracked_obstacles")));
  declareParameter("path_cost", rclcpp::ParameterValue(static_cast<int>(path_cost_)));
  declareParameter("prediction_time", rclcpp::ParameterValue(prediction_time_));
  declareParameter("speed_threshold", rclcpp::ParameterValue(speed_threshold_));
  declareParameter("robot_radius", rclcpp::ParameterValue(robot_radius_));

  node->get_parameter(name_ + ".enabled", enabled_);
  std::string obstacles_topic;
  node->get_parameter(name_ + ".obstacles_topic", obstacles_topic);
  int path_cost = path_cost_;
  node->get_parameter(name_ + ".path_cost", path_cost);
  path_cost_ = static_cast<unsigned char>(std::clamp(path_cost, 1, 254));
  node->get_parameter(name_ + ".prediction_time", prediction_time_);
  node->get_parameter(name_ + ".speed_threshold", speed_threshold_);
  node->get_parameter(name_ + ".robot_radius", robot_radius_);

  // own grid, same size and resolution as the costmap, empty cells are free
  default_value_ = nav2_costmap_2d::FREE_SPACE;
  matchSize();
  current_ = true;

  // the costmap spins this callback group on its own executor thread
  rclcpp::SubscriptionOptions options;
  options.callback_group = callback_group_;
  obstacles_sub_ = node->create_subscription<obstacle_detector::msg::Obstacles>(
    obstacles_topic, rclcpp::SensorDataQoS(),
    [this](obstacle_detector::msg::Obstacles::SharedPtr msg) {
      std::lock_guard<std::mutex> lock(obst_mutex_);
      latest_obst_ = msg;
    },
    options);
}

void DynamicLayer::updateBounds(
  double robot_x, double robot_y, double /*robot_yaw*/,
  double * min_x, double * min_y, double * max_x, double * max_y)
{
  if (layered_costmap_->isRolling()) {
    updateOrigin(robot_x - getSizeInMetersX() / 2, robot_y - getSizeInMetersY() / 2);
  }
  if (!enabled_) {
    return;
  }

  // wipe last cycle's paths from this layer's grid only
  resetMaps();
  drawn_min_x_ = drawn_min_y_ = std::numeric_limits<double>::max();
  drawn_max_x_ = drawn_max_y_ = std::numeric_limits<double>::lowest();

  obstacle_detector::msg::Obstacles::SharedPtr msg;
  {
    std::lock_guard<std::mutex> lock(obst_mutex_);
    msg = latest_obst_;
  }

  if (msg && !msg->circles.empty()) {
    // obstacles are drawn in the costmap's frame (odom for the local costmap)
    const std::string global_frame = layered_costmap_->getGlobalFrameID();
    const bool needs_transform =
      !msg->header.frame_id.empty() && msg->header.frame_id != global_frame;
    geometry_msgs::msg::TransformStamped to_global;
    bool usable = true;
    if (needs_transform) {
      try {
        to_global = tf_->lookupTransform(global_frame, msg->header.frame_id, tf2::TimePointZero);
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          logger_, *clock_, 5000, "DynamicLayer: cannot transform obstacles from %s to %s: %s",
          msg->header.frame_id.c_str(), global_frame.c_str(), ex.what());
        usable = false;
      }
    }

    for (const auto & obst : msg->circles) {
      if (!usable) {
        break;
      }
      geometry_msgs::msg::Point center = obst.center;
      geometry_msgs::msg::Vector3 vel = obst.velocity;
      if (needs_transform) {
        tf2::doTransform(obst.center, center, to_global);
        tf2::doTransform(obst.velocity, vel, to_global);
      }

      //filters only dynamic obstacles
      const double speed = std::hypot(vel.x, vel.y);
      if (speed <= speed_threshold_) {
        continue;
      }

      // stamp the obstacle's disc along its predicted path, about one cell apart
      const double radius = std::max(obst.true_radius + robot_radius_, getResolution());
      const double length = speed * prediction_time_;
      const int steps = std::max(1, static_cast<int>(std::ceil(length / getResolution())));
      for (int k = 0; k <= steps; ++k) {
        const double d = length * k / steps;
        stampDisc(center.x + vel.x / speed * d, center.y + vel.y / speed * d, radius);
      }
    }
  }

  // this cycle's drawing together with last cycle's, so old paths are erased too
  *min_x = std::min({*min_x, drawn_min_x_, last_min_x_});
  *min_y = std::min({*min_y, drawn_min_y_, last_min_y_});
  *max_x = std::max({*max_x, drawn_max_x_, last_max_x_});
  *max_y = std::max({*max_y, drawn_max_y_, last_max_y_});
  last_min_x_ = drawn_min_x_;
  last_min_y_ = drawn_min_y_;
  last_max_x_ = drawn_max_x_;
  last_max_y_ = drawn_max_y_;
}

void DynamicLayer::stampDisc(double cx, double cy, double radius)
{
  drawn_min_x_ = std::min(drawn_min_x_, cx - radius);
  drawn_min_y_ = std::min(drawn_min_y_, cy - radius);
  drawn_max_x_ = std::max(drawn_max_x_, cx + radius);
  drawn_max_y_ = std::max(drawn_max_y_, cy + radius);

  int x0, y0, x1, y1;
  worldToMapEnforceBounds(cx - radius, cy - radius, x0, y0);
  worldToMapEnforceBounds(cx + radius, cy + radius, x1, y1);
  for (int j = y0; j <= y1; ++j) {
    for (int i = x0; i <= x1; ++i) {
      double wx, wy;
      mapToWorld(i, j, wx, wy);
      if (std::hypot(wx - cx, wy - cy) <= radius) {
        costmap_[getIndex(i, j)] = path_cost_;
      }
    }
  }
}

void DynamicLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & costmap_dynamic,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_) {
    return;
  }
  updateWithMax(costmap_dynamic, min_i, min_j, max_i, max_j);
}

}  // namespace custom_cosmap_dynamic_layer

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(custom_cosmap_dynamic_layer::DynamicLayer, nav2_costmap_2d::Layer)
