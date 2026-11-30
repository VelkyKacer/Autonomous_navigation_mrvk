/*
 * Software License Agreement (BSD License)
 *
 * Copyright (c) 2017, Poznan University of Technology
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Poznan University of Technology nor the names
 *       of its contributors may be used to endorse or promote products
 *       derived from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/*
 * Author: Mateusz Przybyla
 *
 * ROS 2 (Jazzy) port. The association logic (cost matrix, fusion, fission, Kalman filtering)
 * is unchanged from ROS 1; only the middleware layer, parameter handling and frame handling differ.
 */

#include "obstacle_detector/obstacle_tracker.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

using std::vector;

namespace obstacle_detector
{

ObstacleTracker::ObstacleTracker(const rclcpp::NodeOptions & options)
: Node("obstacle_tracker", options),
  radius_margin_(0.0),
  p_active_(false),
  p_copy_segments_(true),
  p_tracking_duration_(2.0),
  p_loop_rate_(100.0),
  p_sampling_time_(0.01),
  p_sensor_rate_(10.0),
  p_min_correspondence_cost_(0.3),
  p_std_correspondence_dev_(0.15),
  p_process_variance_(0.01),
  p_process_rate_variance_(0.1),
  p_measurement_variance_(1.0)
{
  declareParams();


  obstacles_pub_ = this->create_publisher<msg::Obstacles>("tracked_obstacles", rclcpp::QoS(10));


  updateParams();

  on_set_params_handle_ = this->add_on_set_parameters_callback(
    std::bind(&ObstacleTracker::validateParams, this, std::placeholders::_1));
  post_set_params_handle_ = this->add_post_set_parameters_callback(
    [this](const std::vector<rclcpp::Parameter> &) { updateParams(); });
}

void ObstacleTracker::declareParams() {
  auto describe = [](const std::string & text) {
    rcl_interfaces::msg::ParameterDescriptor d;
    d.description = text;
    return d;
  };

  this->declare_parameter<bool>("active", true,
    describe("Enable tracking. Setting false publishes one empty message and stops subscribing."));
  this->declare_parameter<bool>("copy_segments", true,
    describe("Copy segments from raw_obstacles into tracked_obstacles."));

  this->declare_parameter<double>("loop_rate", 100.0,
    describe("Rate [Hz] of Kalman prediction and of publishing tracked_obstacles."));
  this->declare_parameter<double>("sensor_rate", 10.0,
    describe("Rate [Hz] at which raw_obstacles arrive (= lidar scan rate). Was hard-coded to 10 Hz in ROS 1."));
  this->declare_parameter<double>("tracking_duration", 2.0,
    describe("Time [s] a tracked obstacle survives without a matching measurement."));
  this->declare_parameter<double>("min_correspondence_cost", 0.3,
    describe("Gate [m]: new and old obstacles further apart than this (in x, y, r) are not associated."));
  this->declare_parameter<double>("std_correspondence_dev", 0.15,
    describe("Kept for compatibility; unused (the velocity-based penalty that used it was disabled upstream)."));
  this->declare_parameter<double>("process_variance", 0.01,
    describe("Kalman process variance of position and radius [m^2]."));
  this->declare_parameter<double>("process_rate_variance", 0.1,
    describe("Kalman process variance of velocity [(m/s)^2]."));
  this->declare_parameter<double>("measurement_variance", 1.0,
    describe("Kalman measurement variance [m^2]. Must be > 0."));
}

rcl_interfaces::msg::SetParametersResult ObstacleTracker::validateParams(const std::vector<rclcpp::Parameter> & parameters) {

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;

  for (const auto & param : parameters) {
    if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE)
      continue;

    const std::string & name = param.get_name();
    const double value = param.as_double();

    const bool must_be_positive = (name == "loop_rate" || name == "sensor_rate" || name == "measurement_variance");
    const bool must_be_non_negative = (name == "tracking_duration" || name == "min_correspondence_cost" ||
                                       name == "std_correspondence_dev" || name == "process_variance" ||
                                       name == "process_rate_variance");

    if ((must_be_positive && !(value > 0.0)) || (must_be_non_negative && !(value >= 0.0))) {
      result.successful = false;
      result.reason = name + (must_be_positive ? " must be > 0" : " must be >= 0");
      return result;
    }
  }

  return result;
}

void ObstacleTracker::updateParams() {
  bool prev_active = p_active_;

  p_active_ = this->get_parameter("active").as_bool();
  p_copy_segments_ = this->get_parameter("copy_segments").as_bool();

  p_loop_rate_ = this->get_parameter("loop_rate").as_double();
  p_sampling_time_ = 1.0 / p_loop_rate_;
  p_sensor_rate_ = this->get_parameter("sensor_rate").as_double();

  p_tracking_duration_ = this->get_parameter("tracking_duration").as_double();
  p_min_correspondence_cost_ = this->get_parameter("min_correspondence_cost").as_double();
  p_std_correspondence_dev_ = this->get_parameter("std_correspondence_dev").as_double();
  p_process_variance_ = this->get_parameter("process_variance").as_double();
  p_process_rate_variance_ = this->get_parameter("process_rate_variance").as_double();
  p_measurement_variance_ = this->get_parameter("measurement_variance").as_double();


  TrackedObstacle::setSamplingTime(p_sampling_time_);
  TrackedObstacle::setCounterSize(static_cast<int>(p_loop_rate_ * p_tracking_duration_));
  TrackedObstacle::setCovariances(p_process_variance_, p_process_rate_variance_, p_measurement_variance_);

  if (p_active_) {

    timer_ = rclcpp::create_timer(this, this->get_clock(), rclcpp::Duration::from_seconds(p_sampling_time_),
                                  std::bind(&ObstacleTracker::timerCallback, this));

    if (!prev_active) {

      obstacles_sub_ = this->create_subscription<msg::Obstacles>(
        "raw_obstacles", rclcpp::QoS(10),
        std::bind(&ObstacleTracker::obstaclesCallback, this, std::placeholders::_1));

      RCLCPP_INFO(this->get_logger(), "[Obstacle Tracker]: Active (loop rate %.1f Hz, sensor rate %.1f Hz)",
                  p_loop_rate_, p_sensor_rate_);
    }
  }
  else if (prev_active) {

    publishEmpty();

    obstacles_sub_.reset();
    timer_.reset();

    tracked_obstacles_.clear();
    untracked_obstacles_.clear();
    obstacles_.circles.clear();
    obstacles_.segments.clear();

    RCLCPP_INFO(this->get_logger(), "[Obstacle Tracker]: Inactive");
  }
}

void ObstacleTracker::timerCallback() {
  updateObstacles();
  publishObstacles();
}

void ObstacleTracker::obstaclesCallback(const msg::Obstacles::ConstSharedPtr new_obstacles) {

  if (new_obstacles->header.frame_id != obstacles_.header.frame_id) {
    if (!obstacles_.header.frame_id.empty()) {
      RCLCPP_WARN(this->get_logger(), "[Obstacle Tracker]: Input frame changed from '%s' to '%s', resetting tracks",
                  obstacles_.header.frame_id.c_str(), new_obstacles->header.frame_id.c_str());
    }
    obstacles_.header.frame_id = new_obstacles->header.frame_id;
    tracked_obstacles_.clear();
    untracked_obstacles_.clear();
  }

  const vector<CircleObstacle>& new_circles = new_obstacles->circles;

  if (new_circles.size() > 0)
    radius_margin_ = new_circles[0].radius - new_circles[0].true_radius;

  if (p_copy_segments_)
    obstacles_.segments.assign(new_obstacles->segments.begin(), new_obstacles->segments.end());
  else
    obstacles_.segments.clear();

  int N = static_cast<int>(new_circles.size());
  int T = static_cast<int>(tracked_obstacles_.size());
  int U = static_cast<int>(untracked_obstacles_.size());

  if (T + U == 0) {
    untracked_obstacles_.assign(new_circles.begin(), new_circles.end());
    return;
  }

  arma::mat cost_matrix;
  calculateCostMatrix(new_circles, cost_matrix);

  vector<int> row_min_indices;
  calculateRowMinIndices(cost_matrix, row_min_indices);

  vector<int> col_min_indices;
  calculateColMinIndices(cost_matrix, col_min_indices);

  vector<int> used_old_obstacles;
  vector<int> used_new_obstacles;

  vector<TrackedObstacle> new_tracked_obstacles;
  vector<CircleObstacle> new_untracked_obstacles;

  for (int i = 0; i < T-1; ++i) {
    if (fusionObstacleUsed(i, col_min_indices, used_new_obstacles, used_old_obstacles))
      continue;

    vector<int> fusion_indices;
    fusion_indices.push_back(i);

    for (int j = i+1; j < T; ++j) {
      if (fusionObstaclesCorrespond(i, j, col_min_indices, used_old_obstacles))
        fusion_indices.push_back(j);
    }

    if (fusion_indices.size() > 1) {
      fuseObstacles(fusion_indices, col_min_indices, new_tracked_obstacles, new_circles);

      // Mark used old and new obstacles
      used_old_obstacles.insert(used_old_obstacles.end(), fusion_indices.begin(), fusion_indices.end());
      used_new_obstacles.push_back(col_min_indices[i]);
    }
  }

  for (int i = 0; i < N-1; ++i) {
    if (fissionObstacleUsed(i, T, row_min_indices, used_new_obstacles, used_old_obstacles))
      continue;

    vector<int> fission_indices;
    fission_indices.push_back(i);

    for (int j = i+1; j < N; ++j) {
      if (fissionObstaclesCorrespond(i, j, row_min_indices, used_new_obstacles))
        fission_indices.push_back(j);
    }

    if (fission_indices.size() > 1) {
      fissureObstacle(fission_indices, row_min_indices, new_tracked_obstacles, new_circles);

      used_old_obstacles.push_back(row_min_indices[i]);
      used_new_obstacles.insert(used_new_obstacles.end(), fission_indices.begin(), fission_indices.end());
    }
  }


  for (int n = 0; n < N; ++n) {
    if (std::find(used_new_obstacles.begin(), used_new_obstacles.end(), n) != used_new_obstacles.end())
      continue;

    if (row_min_indices[n] == -1) {
      new_untracked_obstacles.push_back(new_circles[n]);
    }
    else if (std::find(used_old_obstacles.begin(), used_old_obstacles.end(), row_min_indices[n]) == used_old_obstacles.end()) {
      if (row_min_indices[n] >= 0 && row_min_indices[n] < T) {
        tracked_obstacles_[row_min_indices[n]].correctState(new_circles[n]);
      }
      else if (row_min_indices[n] >= T) {
        TrackedObstacle to(untracked_obstacles_[row_min_indices[n] - T]);
        to.correctState(new_circles[n]);
        for (int i = 0; i < static_cast<int>(p_loop_rate_ / p_sensor_rate_); ++i)
          to.updateState();

        new_tracked_obstacles.push_back(to);
      }

      used_new_obstacles.push_back(n);
    }
  }

  // Remove tracked obstacles that are no longer existent due to fusion or fission and insert new ones
  // Sort in descending order to remove from back of the list
  std::sort(used_old_obstacles.rbegin(), used_old_obstacles.rend());
  for (int idx : used_old_obstacles)
    tracked_obstacles_.erase(tracked_obstacles_.begin() + idx);

  tracked_obstacles_.insert(tracked_obstacles_.end(), new_tracked_obstacles.begin(), new_tracked_obstacles.end());

  // Remove old untracked obstacles and save new ones
  untracked_obstacles_.clear();
  untracked_obstacles_.assign(new_untracked_obstacles.begin(), new_untracked_obstacles.end());
}

double ObstacleTracker::obstacleCostFunction(const CircleObstacle& new_obstacle, const CircleObstacle& old_obstacle) {

  const double dx = new_obstacle.center.x - old_obstacle.center.x;
  const double dy = new_obstacle.center.y - old_obstacle.center.y;
  const double dr = new_obstacle.radius - old_obstacle.radius;

  return std::sqrt(dx * dx + dy * dy + dr * dr);
}

void ObstacleTracker::calculateCostMatrix(const vector<CircleObstacle>& new_obstacles, arma::mat& cost_matrix) {

  int N = static_cast<int>(new_obstacles.size());
  int T = static_cast<int>(tracked_obstacles_.size());
  int U = static_cast<int>(untracked_obstacles_.size());

  cost_matrix = arma::mat(N, T + U, arma::fill::zeros);

  for (int n = 0; n < N; ++n) {
    for (int t = 0; t < T; ++t)
      cost_matrix(n, t) = obstacleCostFunction(new_obstacles[n], tracked_obstacles_[t].getObstacle());

    for (int u = 0; u < U; ++u)
      cost_matrix(n, u + T) = obstacleCostFunction(new_obstacles[n], untracked_obstacles_[u]);
  }
}

void ObstacleTracker::calculateRowMinIndices(const arma::mat& cost_matrix, vector<int>& row_min_indices) {

  int N = static_cast<int>(cost_matrix.n_rows);
  int T = static_cast<int>(tracked_obstacles_.size());
  int U = static_cast<int>(untracked_obstacles_.size());

  row_min_indices.assign(N, -1); // Minimum index -1 means no correspondence has been found

  for (int n = 0; n < N; ++n) {
    double min_cost = p_min_correspondence_cost_;

    for (int t = 0; t < T; ++t) {
      if (cost_matrix(n, t) < min_cost) {
        min_cost = cost_matrix(n, t);
        row_min_indices[n] = t;
      }
    }

    for (int u = 0; u < U; ++u) {
      if (cost_matrix(n, u + T) < min_cost) {
        min_cost = cost_matrix(n, u + T);
        row_min_indices[n] = u + T;
      }
    }
  }
}

void ObstacleTracker::calculateColMinIndices(const arma::mat& cost_matrix, vector<int>& col_min_indices) {
  /*
   * Vector of column minimal indices keeps the indices of new obstacles that has the minimum
   * cost related to each of old (tracked and untracked) obstacles, i.e. col_min_indices[i]
   * keeps the index of new obstacle that has the minimum cost with i-th old obstacle.
   */
  int N = static_cast<int>(cost_matrix.n_rows);
  int T = static_cast<int>(tracked_obstacles_.size());
  int U = static_cast<int>(untracked_obstacles_.size());

  col_min_indices.assign(T + U, -1); // Minimum index -1 means no correspondence has been found

  for (int t = 0; t < T; ++t) {
    double min_cost = p_min_correspondence_cost_;

    for (int n = 0; n < N; ++n) {
      if (cost_matrix(n, t) < min_cost) {
        min_cost = cost_matrix(n, t);
        col_min_indices[t] = n;
      }
    }
  }

  for (int u = 0; u < U; ++u) {
    double min_cost = p_min_correspondence_cost_;

    for (int n = 0; n < N; ++n) {
      if (cost_matrix(n, u + T) < min_cost) {
        min_cost = cost_matrix(n, u + T);
        col_min_indices[u + T] = n;
      }
    }
  }
}

bool ObstacleTracker::fusionObstacleUsed(const int idx, const vector<int> &col_min_indices, const vector<int> &used_new, const vector<int> &used_old) {
  /*
   * This function returns true if:
   * - idx-th old obstacle was already used
   * - obstacle to which idx-th old obstacle corresponds was already used
   * - there is no corresponding obstacle
   */

  return (std::find(used_old.begin(), used_old.end(), idx) != used_old.end() ||
          std::find(used_new.begin(), used_new.end(), col_min_indices[idx]) != used_new.end() ||
          col_min_indices[idx] < 0);
}

bool ObstacleTracker::fusionObstaclesCorrespond(const int idx, const int jdx, const vector<int>& col_min_indices, const vector<int>& used_old) {
  /*
   * This function returns true if:
   * - both old obstacles correspond to the same new obstacle
   * - jdx-th old obstacle was not yet used
   */

  return (col_min_indices[idx] == col_min_indices[jdx] &&
          std::find(used_old.begin(), used_old.end(), jdx) == used_old.end());
}

bool ObstacleTracker::fissionObstacleUsed(const int idx, const int T, const vector<int>& row_min_indices, const vector<int>& used_new, const vector<int>& used_old) {
  /*
   * This function returns true if:
   * - idx-th new obstacle was already used
   * - obstacle to which idx-th new obstacle corresponds was already used
   * - there is no corresponding obstacle
   * - obstacle to which idx-th new obstacle corresponds is untracked
   */

  return (std::find(used_new.begin(), used_new.end(), idx) != used_new.end() ||
          std::find(used_old.begin(), used_old.end(), row_min_indices[idx]) != used_old.end() ||
          row_min_indices[idx] < 0 ||
          row_min_indices[idx] >= T);
}

bool ObstacleTracker::fissionObstaclesCorrespond(const int idx, const int jdx, const vector<int>& row_min_indices, const vector<int>& used_new) {
  /*
   * This function returns true if:
   * - both new obstacles correspond to the same old obstacle
   * - jdx-th new obstacle was not yet used
   */

  return (row_min_indices[idx] == row_min_indices[jdx] &&
          std::find(used_new.begin(), used_new.end(), jdx) == used_new.end());
}

void ObstacleTracker::fuseObstacles(const vector<int>& fusion_indices, const vector<int> &col_min_indices,
                                    vector<TrackedObstacle>& new_tracked, const vector<CircleObstacle>& new_circles) {
  CircleObstacle c;   // ROS 2 messages are zero-initialised by their default constructor

  double sum_var_x  = 0.0;
  double sum_var_y  = 0.0;
  double sum_var_vx = 0.0;
  double sum_var_vy = 0.0;
  double sum_var_r  = 0.0;

  for (int idx : fusion_indices) {
    c.center.x += tracked_obstacles_[idx].getObstacle().center.x / tracked_obstacles_[idx].getKFx().P(0,0);
    c.center.y += tracked_obstacles_[idx].getObstacle().center.y / tracked_obstacles_[idx].getKFy().P(0,0);
    c.velocity.x += tracked_obstacles_[idx].getObstacle().velocity.x / tracked_obstacles_[idx].getKFx().P(1,1);
    c.velocity.y += tracked_obstacles_[idx].getObstacle().velocity.y / tracked_obstacles_[idx].getKFy().P(1,1);
    c.radius += tracked_obstacles_[idx].getObstacle().radius / tracked_obstacles_[idx].getKFr().P(0,0);

    sum_var_x += 1.0 / tracked_obstacles_[idx].getKFx().P(0,0);
    sum_var_y += 1.0 / tracked_obstacles_[idx].getKFy().P(0,0);
    sum_var_vx += 1.0 / tracked_obstacles_[idx].getKFx().P(1,1);
    sum_var_vy += 1.0 / tracked_obstacles_[idx].getKFy().P(1,1);
    sum_var_r += 1.0 / tracked_obstacles_[idx].getKFr().P(0,0);
  }

  c.center.x /= sum_var_x;
  c.center.y /= sum_var_y;
  c.velocity.x /= sum_var_vx;
  c.velocity.y /= sum_var_vy;
  c.radius /= sum_var_r;

  TrackedObstacle to(c);
  to.correctState(new_circles[col_min_indices[fusion_indices.front()]]);
  for (int i = 0; i < static_cast<int>(p_loop_rate_ / p_sensor_rate_); ++i)
    to.updateState();

  new_tracked.push_back(to);
}

void ObstacleTracker::fissureObstacle(const vector<int>& fission_indices, const vector<int>& row_min_indices,
                                      vector<TrackedObstacle>& new_tracked, const vector<CircleObstacle>& new_circles) {
  // For each new obstacle taking part in fission create a tracked obstacle from the original old one and update it with the new one
  for (int idx : fission_indices) {
    TrackedObstacle to = tracked_obstacles_[row_min_indices[idx]];
    to.correctState(new_circles[idx]);
    for (int i = 0; i < static_cast<int>(p_loop_rate_ / p_sensor_rate_); ++i)
      to.updateState();

    new_tracked.push_back(to);
  }
}

void ObstacleTracker::updateObstacles() {
  for (auto it = tracked_obstacles_.begin(); it != tracked_obstacles_.end(); ) {
    if (it->hasFaded()) {
      it = tracked_obstacles_.erase(it);
    }
    else {
      it->updateState();
      ++it;
    }
  }
}

void ObstacleTracker::publishObstacles() {
  // Nothing to publish until the first raw_obstacles message tells us the frame
  if (obstacles_.header.frame_id.empty())
    return;

  obstacles_.circles.clear();

  for (const auto& tracked_obstacle : tracked_obstacles_) {
    CircleObstacle ob = tracked_obstacle.getObstacle();
    ob.true_radius = ob.radius - radius_margin_;
    obstacles_.circles.push_back(ob);
  }

  auto obstacles_msg = std::make_unique<msg::Obstacles>(obstacles_);
  obstacles_msg->header.stamp = this->now();

  obstacles_pub_->publish(std::move(obstacles_msg));
}

void ObstacleTracker::publishEmpty() {
  if (obstacles_.header.frame_id.empty())
    return;   // never published anything, so there is nothing to clear

  auto obstacles_msg = std::make_unique<msg::Obstacles>();
  obstacles_msg->header.frame_id = obstacles_.header.frame_id;
  obstacles_msg->header.stamp = this->now();
  obstacles_pub_->publish(std::move(obstacles_msg));
}

}  // namespace obstacle_detector

// Ugly initialization of static members of tracked obstacles...
int    obstacle_detector::TrackedObstacle::s_fade_counter_size_     = 0;
double obstacle_detector::TrackedObstacle::s_sampling_time_         = 100.0;
double obstacle_detector::TrackedObstacle::s_process_variance_      = 0.0;
double obstacle_detector::TrackedObstacle::s_process_rate_variance_ = 0.0;
double obstacle_detector::TrackedObstacle::s_measurement_variance_  = 0.0;

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(obstacle_detector::ObstacleTracker)
