#include <memory>
#include <functional>

#include "rclcpp/rclcpp.hpp"
#include "mag658_msgs/msg/mag_data.hpp"

class MagAnalysis : public rclcpp::Node
{
public:
    MagAnalysis() : Node("mag_analysis")
    {
        subscription_ = this->create_subscription<mag658_msgs::msg::MagData>(
            "/mag658/data", 10, std::bind(&MagAnalysis::subscription_callback, this, std::placeholders::_1));
    }

private:
    void subscription_callback(const mag658_msgs::msg::MagData::SharedPtr msg)
    {
        RCLCPP_INFO(
            this->get_logger(),
            "Current Count=%d | mag=(%.6f, %.6f, %.6f) | accel=(%.6f, %.6f, %.6f) | temp=%.6f",
            msg->packet_number,
            msg->mag_x, msg->mag_y, msg->mag_z,
            msg->accel_x, msg->accel_y, msg->accel_z,
            msg->temperature
        );
    }

    rclcpp::Subscription<mag658_msgs::msg::MagData>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<MagAnalysis>());
    rclcpp::shutdown();
    return 0;
}