#ifndef CUSTOM_NAV_DYNAMIC_COSTMAP_HPP
#define CUSTOM_NAV_DYNAMIC_COSTMAP_HPP

#include <limits>
#include <mutex>

#include "rclcpp/rclcpp.hpp"
#include "nav2_costmap_2d/costmap_layer.hpp"
#include "nav2_costmap_2d/layered_costmap.hpp"
#include "obstacle_detector/msg/obstacles.hpp"

namespace custom_cosmap_dynamic_layer
{

class DynamicLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  // Declares parameters
  void onInitialize() override;

  // Redraws the predicted paths of moving obstacles into this layer's grid and reports the
  // area drawn this cycle together with the area drawn last cycle
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;

  // Merges this layer's grid into the master costmap, keeping the higher cost per cell
  void updateCosts(
    nav2_costmap_2d::Costmap2D & costmap_dynamic,
    int min_i, int min_j, int max_i, int max_j) override;

  void reset() override {resetMaps();}
  bool isClearable() override {return true;}

private:
  // Sets every cell within radius of (cx, cy) to path_cost_ and grows the drawn box
  void stampDisc(double cx, double cy, double radius);

  rclcpp::Subscription<obstacle_detector::msg::Obstacles>::SharedPtr obstacles_sub_;
  obstacle_detector::msg::Obstacles::SharedPtr latest_obst_;
  std::mutex obst_mutex_;

  unsigned char path_cost_ {150};
  double prediction_time_ {2.0};   /* how far ahead the path is drawn [s]
                                    will probably make it a function of obstacle speed, size and max robot speed */
  double speed_threshold_ {0.12};
  double robot_radius_ {0.0};

  double drawn_min_x_ {std::numeric_limits<double>::max()};
  double drawn_min_y_ {std::numeric_limits<double>::max()};
  double drawn_max_x_ {std::numeric_limits<double>::lowest()};
  double drawn_max_y_ {std::numeric_limits<double>::lowest()};
  double last_min_x_ {std::numeric_limits<double>::max()};
  double last_min_y_ {std::numeric_limits<double>::max()};
  double last_max_x_ {std::numeric_limits<double>::lowest()};
  double last_max_y_ {std::numeric_limits<double>::lowest()};
};

}  // namespace custom_cosmap_dynamic_layer

#endif  // CUSTOM_NAV_DYNAMIC_COSTMAP_HPP
