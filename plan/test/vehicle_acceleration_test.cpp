#include "datapool.h"
#include <limits>
#include <thread>

int main(int argc, char** argv)
{
    using namespace std::chrono_literals;
    using Accel = geometry_msgs::msg::AccelStamped;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("vehicle_acceleration_test");
    DataPool::Initialize(node);
    auto* pool = DataPool::getInstance();
    auto publisher = node->create_publisher<Accel>("/vehicle/acceleration", 10);
    auto msg = std::make_shared<Accel>();
    msg->header.frame_id = "map";
    msg->header.stamp = node->now();
    msg->accel.linear.x = 1.25;
    msg->accel.linear.y = -2.5;
    msg->accel.linear.z = 0.4;
    const auto matches = [&](double longitudinal) {
        const auto p = pool->get_currect_position();
        return p.ax == 1.25 && p.ay == -2.5 && p.az == 0.4 &&
               std::abs(p.a - longitudinal) < 1e-9;
    };
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    while (!matches(1.25) && std::chrono::steady_clock::now() < deadline) {
        publisher->publish(*msg);
        std::this_thread::sleep_for(10ms);
        rclcpp::spin_some(node);
    }
    if (!matches(1.25)) throw std::runtime_error("Acceleration topic delivery failed");

    auto location = std::make_shared<Location>();
    location->status = 1;
    location->car_pose.orientation.z = std::sqrt(0.5);
    location->car_pose.orientation.w = std::sqrt(0.5);
    location->timestamp = node->now().nanoseconds() / 1000;
    pool->receive_location_data(location);
    if (!matches(-2.5)) throw std::runtime_error("Heading update lost signed acceleration");

    msg->header.frame_id = "base_link";
    msg->accel.linear.y = 5.0;
    pool->receive_acceleration_data(msg);
    if (!matches(-2.5)) throw std::runtime_error("Unexpected frame accepted");
    msg->header.frame_id = "map";
    msg->accel.linear.z = std::numeric_limits<double>::quiet_NaN();
    pool->receive_acceleration_data(msg);
    if (!matches(-2.5)) throw std::runtime_error("Non-finite acceleration accepted");
    rclcpp::shutdown();
    return 0;
}
