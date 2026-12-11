#include "datapool.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>
#include <vector>

void Require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

int main(int argc, char** argv)
{
    try {
        Require(argc > 1, "Expected threshold argument missing");
        const double threshold = std::stod(argv[1]);
        rclcpp::init(argc, argv);
        auto node = std::make_shared<rclcpp::Node>("obstacle_motion_test");
        DataPool::Initialize(node);
        auto* pool = DataPool::getInstance();
        Require(pool->obstacle_static_speed_threshold == threshold, "Threshold configuration not loaded");
        auto publisher = node->create_publisher<igv_msgs::msg::ObstacleBoxArray>("/obstacles/boxes", 5);
        auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        while (publisher->get_subscription_count() == 0 && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        Require(publisher->get_subscription_count() == 1, "Obstacle subscription missing");

        igv_msgs::msg::ObstacleBoxArray snapshot;
        snapshot.header.frame_id = "map";
        snapshot.header.stamp = node->now();
        std::vector<ObsType> expected_types;
        const auto add = [&](const std::string& id, double vx, double vy, double vz, ObsType type) {
            igv_msgs::msg::ObstacleBox box;
            box.id = id;
            box.pose.position.x = snapshot.boxes.size();
            box.pose.orientation.w = 1.0;
            box.size.x = 2.0;
            box.size.y = 1.0;
            box.size.z = 1.0;
            box.velocity.x = vx;
            box.velocity.y = vy;
            box.velocity.z = vz;
            box.acceleration.x = 0.2;
            box.acceleration.y = -0.3;
            box.acceleration.z = 0.4;
            snapshot.boxes.push_back(box);
            expected_types.push_back(type);
        };
        add("stationary", 0, 0, 0, static_obs);
        add("forward", threshold * 2, 0, 0, dynamic_obs);
        add("lateral", 0, -threshold * 2, 0, dynamic_obs);
        add("vertical", 0, 0, threshold * 2, dynamic_obs);
        add("below_threshold", threshold * 0.5, 0, 0, static_obs);
        add("at_threshold", threshold, 0, 0, static_obs);
        add("reverse", -threshold * 2, 0, 0, dynamic_obs);
        add("diagonal", threshold * 0.8, threshold * 0.8, 0, dynamic_obs);
        const auto valid_count = snapshot.boxes.size();
        auto invalid = snapshot.boxes.front();
        invalid.id = "invalid_velocity";
        invalid.velocity.x = std::numeric_limits<double>::quiet_NaN();
        snapshot.boxes.push_back(invalid);
        invalid = snapshot.boxes.front();
        invalid.id = "invalid_acceleration";
        invalid.acceleration.z = std::numeric_limits<double>::infinity();
        snapshot.boxes.push_back(invalid);
        publisher->publish(snapshot);
        deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (pool->get_obstacle_group().size() != valid_count && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        const auto received = pool->get_obstacle_group();
        Require(received.size() == valid_count, "Obstacle delivery or non-finite motion filtering failed");
        for (std::size_t i = 0; i < received.size(); ++i) {
            const auto& box = snapshot.boxes[i];
            const auto& obstacle = received[i];
            Require(obstacle.id == box.id && obstacle.type == expected_types[i], "ID or motion type mismatch: " + box.id);
            const auto expected_time = static_cast<std::uint64_t>(snapshot.header.stamp.sec) * 1'000'000 +
                                       snapshot.header.stamp.nanosec / 1000;
            Require(obstacle.observation_time && *obstacle.observation_time == expected_time,
                    "Observation timestamp not retained");
            Require(obstacle.velocity == Eigen::Vector3d(box.velocity.x, box.velocity.y, box.velocity.z), "Velocity data changed");
            Require(obstacle.acceleration == Eigen::Vector3d(box.acceleration.x, box.acceleration.y, box.acceleration.z), "Acceleration data changed");
            Require(obstacle.center.x == box.pose.position.x && obstacle.halfExtents.x == 1.0 &&
                    obstacle.halfExtents.y == 0.5 && obstacle.obs_status == untreated, "Geometry or processing status changed");
        }
        snapshot.boxes.clear();
        publisher->publish(snapshot);
        deadline = std::chrono::steady_clock::now() + std::chrono::seconds(3);
        while (!pool->get_obstacle_group().empty() && std::chrono::steady_clock::now() < deadline) {
            rclcpp::spin_some(node);
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        Require(pool->get_obstacle_group().empty(), "Empty snapshot did not clear obstacles");
        std::cout << "PASS: obstacle topic delivery, velocity/acceleration/ID retention, 3D speed classification, threshold "
                  << threshold << ", non-finite filtering, empty snapshots\n";
        rclcpp::shutdown();
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        if (rclcpp::ok()) rclcpp::shutdown();
        return 1;
    }
}
