#include <algorithm>
#include <cmath>
#include <functional>
#include <memory>
#include <random>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class Noisegenerator : public rclcpp::Node
{
public:
    Noisegenerator() : Node("noise_generator")
    {
        subscription_ = create_subscription<sensor_msgs::msg::LaserScan>(
          "/scan", rclcpp::SensorDataQoS(),
          std::bind(&Noisegenerator::scan_callback, this, std::placeholders::_1));
        publisher_ = this->create_publisher<sensor_msgs::msg::LaserScan>("/noisy_scan", 10);
    }

private:

    void scan_callback(const sensor_msgs::msg::LaserScan::SharedPtr received_scan)
    {
        sensor_msgs::msg::LaserScan noisy_scan = *received_scan;

        for (auto & r : noisy_scan.ranges)
        {
            if ((blip_chance_(rng_)|| !std::isfinite(r))) {
                r=blip_value_(rng_);

            }
            else
            {

                    r += noise_(rng_);
                    r = std::clamp(r, noisy_scan.range_min, noisy_scan.range_max);

            }
        }

        publisher_->publish(noisy_scan);
    }

    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr subscription_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr publisher_;

    std::mt19937 rng_{std::random_device{}()};
    std::normal_distribution<float> noise_{0.0f, 0.02f};
    std::bernoulli_distribution blip_chance_{0.002};
    std::uniform_real_distribution<float> blip_value_{0.1f, 4.0f};

};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Noisegenerator>());
    rclcpp::shutdown();
    return 0;
}