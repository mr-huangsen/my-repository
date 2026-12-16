#include "plan.h"
#include <chrono>
#include <iostream>
#include <thread>
#include <sstream>
#include <spdlog/sinks/ostream_sink.h>

int main(int argc, char** argv)
{
    using namespace std::chrono_literals;
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>("emplan_node_test");
    DataPool::Initialize(node);
    auto* pool = DataPool::getInstance();
    const auto& config = pool->get_emplan_config();
    if (pool->plan_type != 3 || config.lat.dp.rows != 7 || config.lat.qp.size != 42 ||
        config.lat.dp.sample_s != 4.0 || config.lon.steps != 8 || config.lon.target_speed != 2.0 ||
        config.lon.control_cycle != 0.04 || config.vehicle.length != 2.4 || config.vehicle.width != 1.6 ||
        config.vehicle.height != 0.9 || config.vehicle.wheelbase != 1.6 ||
        config.vehicle.lf != 0.6 || config.vehicle.lr != 1.0 ||
        pool->get_currect_position().l != 0.0 || pool->get_currect_position().length != 2.4 ||
        pool->get_ilqr_config().wheelbase != 1.6 ||
        pool->get_lattic_config().vehicle.width != 1.6 || pool->get_ilqr_config().length != 2.4) {
        std::cerr << "EM parameter overrides missing\n";
        return 1;
    }
    auto line = [](double offset) {
        auto path = std::make_shared<nav_msgs::msg::Path>();
        for (int i = 0; i <= 300; ++i) {
            auto& p = path->poses.emplace_back().pose.position;
            p.x = i * 0.2;
            p.y = offset;
        }
        return path;
    };
    pool->receive_ref_line(line(0));
    pool->receive_left_bound(line(3));
    pool->receive_right_bound(line(-3));
    auto location = std::make_shared<Location>();
    location->car_pose.position.x = 3;
    location->car_pose.orientation.w = 1;
    location->status = 1;
    // 通过仿真消息入口传入慢速前车，验证动态分类、报文尺寸及 ST 跟车约束。
    auto boxes = std::make_shared<igv_msgs::msg::ObstacleBoxArray>();
    boxes->header.frame_id = "map";
    const auto observed = node->now();
    boxes->header.stamp = observed;
    auto& lead = boxes->boxes.emplace_back();
    lead.pose.position.x = 7;
    lead.pose.orientation.w = 1;
    lead.size.x = 1.8;
    lead.size.y = lead.size.z = 1;
    lead.velocity.x = 0.5;
    pool->receive_obstacle_boxes(boxes);
    Trajectory::ConstSharedPtr received;
    auto sub = node->create_subscription<Trajectory>("/trajectory_path", 5,
        [&](Trajectory::ConstSharedPtr msg) { received = msg; });
    std::ostringstream logs;
    auto sink = std::make_shared<spdlog::sinks::ostream_sink_mt>(logs);
    spdlog::register_logger(std::make_shared<spdlog::logger>("commonlog", sink));
    Plan planner(node);
    const auto deadline = std::chrono::steady_clock::now() + 4s;
    while (!received && std::chrono::steady_clock::now() < deadline) {
        location->timestamp = node->now().nanoseconds() / 1000;
        pool->receive_location_data(location);
        rclcpp::spin_some(node);
        std::this_thread::sleep_for(5ms);
    }
    if (!received || received->flag_stop != 0 || received->waypoint.size() != 101 ||
        received->waypoint.back().v <= 0 ||
        received->waypoint.back().timestamp - received->waypoint.front().timestamp != 4'000'000) {
        std::cerr << "EM did not publish a timed trajectory\n";
        return 1;
    }
    for (const auto& point : received->waypoint) {
        const double t = point.timestamp * 1e-6 - observed.seconds();
        const double rear = lead.pose.position.x + t * lead.velocity.x - lead.size.x / 2;
        if (point.x + config.vehicle.frontExtent() + config.lon.buffer_s > rear + 1e-4) {
            std::cerr << "Published trajectory violated the simulated obstacle boundary\n";
            return 1;
        }
    }
    // 将前车移到规划起点，验证实际节点输出的失败原因和各阶段耗时。
    lead.pose.position.x = 3;
    boxes->header.stamp = node->now();
    pool->receive_obstacle_boxes(boxes);
    const auto failure_deadline = std::chrono::steady_clock::now() + 2s;
    // 迭代模式可能先生成虚拟障碍物并在横向拦截。清空历史轨迹后，下一帧由 ST 直接检查。
    while (std::chrono::steady_clock::now() < failure_deadline) {
        location->timestamp = node->now().nanoseconds() / 1000;
        pool->receive_location_data(location);
        rclcpp::spin_some(node);
        if (received->flag_stop == 2 && logs.str().find("reason=lon.dp") != std::string::npos) break;
        std::this_thread::sleep_for(5ms);
    }
    spdlog::drop("commonlog");
    rclcpp::shutdown();
    const auto output = logs.str();
    for (const auto* key : {"plan_timing frame=", "status=ok", "lat_dp_ms=", "lat_qp_ms=",
                            "lon_st_graph_ms=", "lon_dp_ms=", "plan_failed frame=",
                            "reason=lon.dp", "status=failed", "lon_qp_ms=-1.000"}) {
        if (output.find(key) == std::string::npos) {
            std::cerr << "Missing planner log field " << key << '\n';
            return 1;
        }
    }
    if (received->flag_stop != 2) return 1;
    return 0;
}
