
#include <functional>
#include <memory>
#include <cmath>
#include <limits>
#include <optional>
#include <string>
#include <vector>
 
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/qos.hpp"
#include "obstacle_detector/msg/obstacles.hpp"
#include "obstacle_detector/msg/circle_obstacle.hpp"
#include "geometry_msgs/msg/point.hpp"

namespace obstacle_filter
{
    class ObstFilter : public rclcpp::Node
    {
    public:
        explicit ObstFilter(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
        : Node("scan_cleaner", options)
        {
            tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

            obstacles_sub_ = this->create_subscription<obstacle_detector::msg::Obstacles>(
              "/tracked_obstacles", rclcpp::QoS(10),
              [this](obstacle_detector::msg::Obstacles::ConstSharedPtr msg) { last_obstacles_ = msg; });

            scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
              "/scan", rclcpp::SensorDataQoS(),
              std::bind(&ObstFilter::scanCallback, this, std::placeholders::_1));

            scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>(
              "/static_scan", rclcpp::QoS(10));

        }

    private:
        void scanCallback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan)
        {
            sensor_msgs::msg::LaserScan cleaned_scan=*scan;
            double timestamp = rclcpp::Time(scan->header.stamp).seconds();
            // since scan always lags behind obstacles this is necessary to prevent errors
            if (!last_obstacles_) return;
            if (std::abs(timestamp-rclcpp::Time(last_obstacles_->header.stamp).seconds()) > 0.2) return;
            //if there are no dynamic obstacles it just publishes the scan
            std::vector<obstacle_detector::msg::CircleObstacle> obstacles=ProcessObstacles(timestamp);
            if (obstacles.empty())
            {
                scan_pub_->publish(*scan);
                return;
            }

            std::optional<geometry_msgs::msg::TransformStamped> odom_to_laser =
                Get_transform(rclcpp::Time(scan->header.stamp),last_obstacles_->header.frame_id,scan->header.frame_id);
            //handles incorrect transforms
            if (!odom_to_laser)return;
            transform_obstacles(*odom_to_laser,obstacles);

            auto start_angle=cleaned_scan.angle_min;
            auto angle_delta=cleaned_scan.angle_increment;
            geometry_msgs::msg::Point ray_position;
            int i=0;
            for (auto & ray : cleaned_scan.ranges)
            {
                if (!std::isfinite(ray)){
                    i++;
                    continue;
                }
                const double angle = start_angle + i * angle_delta;
                ray_position.x = ray * std::cos(angle);
                ray_position.y = ray * std::sin(angle);
                ray_position.z = 0.0;
                for (const auto & obst : obstacles)
                {
                    const double dx = ray_position.x - obst.center.x;
                    const double dy = ray_position.y - obst.center.y;
                    const double r  = obst.true_radius;

                    if (dx * dx + dy * dy <= r * r)
                    {
                        ray = std::numeric_limits<float>::quiet_NaN();
                        break;
                    }
                }

                i++;
            }




            scan_pub_->publish(cleaned_scan);
        }
        std::vector<obstacle_detector::msg::CircleObstacle> ProcessObstacles(double & scan_time)
        {


            std::vector<obstacle_detector::msg::CircleObstacle> obstacles;
            const double obstacles_time = rclcpp::Time(last_obstacles_->header.stamp).seconds();
            const double dt = scan_time - obstacles_time;

            //const std::string & frame = last_obstacles_->header.frame_id;

            for (auto c : last_obstacles_->circles)
            {
                if (sqrt(c.velocity.x*c.velocity.x + c.velocity.y*c.velocity.y) < obstacle_min_vel_ )continue;


                c.center.x=c.center.x + dt * c.velocity.x;
                c.center.y=c.center.y + dt * c.velocity.y;
                c.true_radius=c.true_radius+circle_inflation_radius_;


                obstacles.push_back(c);
            }
            return obstacles;
        }
        std::optional<geometry_msgs::msg::TransformStamped> Get_transform(rclcpp::Time scan_time,std::string obst_frame,std::string scan_frame)
        {
            //returns if tf takes too long to respond
            try {
                return tf_buffer_->lookupTransform(
                    scan_frame,
                    obst_frame,
                    scan_time,
                    rclcpp::Duration::from_seconds(0.05));
            }
            catch (const tf2::TransformException & ex) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "TF: %s", ex.what());
                return std::nullopt;
            }
        }
        void transform_obstacles(const geometry_msgs::msg::TransformStamped transform,std::vector<obstacle_detector::msg::CircleObstacle> & obstacles)
        {
            double yaw=2*atan2(transform.transform.rotation.z,transform.transform.rotation.w);
            for (auto & obst : obstacles)
            {
                double temp_x=obst.center.x;


                obst.center.x=cos(yaw)*obst.center.x-sin(yaw)*obst.center.y;
                obst.center.y=sin(yaw)*temp_x+cos(yaw)*obst.center.y;
                obst.center.x=obst.center.x+transform.transform.translation.x;
                obst.center.y=obst.center.y+transform.transform.translation.y;

            }

        }

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
        rclcpp::Subscription<obstacle_detector::msg::Obstacles>::SharedPtr obstacles_sub_;
        rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
        double circle_inflation_radius_ = 0.12;
        double obstacle_min_vel_ = 0.12;
        std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
        std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

        obstacle_detector::msg::Obstacles::ConstSharedPtr last_obstacles_;
    };
}
int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<obstacle_filter::ObstFilter>());
    rclcpp::shutdown();
    return 0;
}
 