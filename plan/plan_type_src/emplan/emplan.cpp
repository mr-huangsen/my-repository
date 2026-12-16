#include "emplan/emplan.h"
#include "common/OBB.h"

#include <algorithm>
#include <cmath>
#include <limits>

EmPlanner::EmPlanner(const EmPlanConfig& config)
    : vehicle(config.vehicle)
{
    lateral = std::make_shared<LatPlan>(config);
    longitudinal = std::make_shared<LonPlan>(config);
}

LocalTrajectory EmPlanner::run(const Position& start, const LocalTrajectory& reference,
                               const LocalTrajectory& left, const LocalTrajectory& right,
                               const ObstacleGroup& obstacles, const LocalTrajectory& last_trajectory,
                               EmPlanDiagnostics* diagnostics, bool iteration_mode)
{
    EmPlanDiagnostics local;
    auto& stats = diagnostics ? *diagnostics : local;
    stats = {};

    ObstacleGroup static_obstacles, dynamic_obstacles;
    {
        PlanTimer timer(stats.classify_ms);
        for (const auto& obs : obstacles) {
            if (obs.type == static_obs) {
                static_obstacles.push_back(obs);
            } else if (obs.type == dynamic_obs) {
                dynamic_obstacles.push_back(obs);
            }
        }
        stats.static_count = static_obstacles.size();
        stats.dynamic_count = dynamic_obstacles.size();
    }

    // 迭代模式下，检查上一帧的剩余轨迹，在预测碰撞处生成本帧 SL 使用的虚拟障碍物。
    if (iteration_mode && !last_trajectory.empty()) {
        for (const auto& obs : dynamic_obstacles) {
            const auto prediction = predict_path(obs, last_trajectory, start.time);
            check_collision(last_trajectory, prediction, obs, static_obstacles);
        }
    }

    // 先运行静态障碍物的SL规划，获取到静态障碍物的最优路径后，再运行ST规划，获取到动态障碍物的最优速度。
    const auto path = lateral->Run(start, reference, left, right, static_obstacles, &stats);
    if (path.empty()) return {};
    // 虚拟障碍物只参与横向规划，纵向仍使用原始动态障碍物进行 ST 检查。
    return longitudinal->Run(path, dynamic_obstacles, &stats);
}

LocalTrajectory EmPlanner::predict_path(const Obstacle& obs, const LocalTrajectory& last_trajectory,
                                        std::uint64_t start_time)
{
    // 上一帧可能包含已执行的拼接段。只在剩余轨迹的时间戳上匀速预测，时间单位为微秒。
    const auto first = std::lower_bound(last_trajectory.begin(), last_trajectory.end(), start_time,
        [](const Position& p, std::uint64_t time) { return p.time < time; });
    const auto observed = obs.observation_time.value_or(start_time);
    LocalTrajectory prediction;
    prediction.reserve(last_trajectory.end() - first);
    for (auto it = first; it != last_trajectory.end(); ++it) {
        const double dt = (static_cast<double>(it->time) - static_cast<double>(observed)) * 1e-6;
        auto& p = prediction.emplace_back();
        p.time = it->time;
        p.x = obs.center.x + obs.velocity.x() * dt;
        p.y = obs.center.y + obs.velocity.y() * dt;
        p.z = obs.center.z;
        p.yaw = obs.rotation;
    }
    return prediction;
}

void EmPlanner::check_collision(const LocalTrajectory& last_trajectory, const LocalTrajectory& prediction,
                                const Obstacle& obs, ObstacleGroup& static_obstacles) const
{
    if (prediction.empty() || prediction.size() > last_trajectory.size()) return;

    // 预测点与上一帧末尾的轨迹点逐一同刻对应。用车身几何中心查找最近点。
    const auto first = last_trajectory.end() - prediction.size();
    OBB car{};
    car.halfExtents.x = vehicle.length * 0.5;
    car.halfExtents.y = vehicle.width * 0.5;
    car.halfExtents.z = vehicle.height * 0.5;
    double min_distance_sq = std::numeric_limits<double>::infinity();
    const Position* closest = nullptr;
    for (std::size_t i = 0; i < prediction.size(); ++i) {
        const auto& pose = first[i];
        const double x = pose.x + vehicle.centerOffset() * std::cos(pose.yaw);
        const double y = pose.y + vehicle.centerOffset() * std::sin(pose.yaw);
        const double dx = x - prediction[i].x;
        const double dy = y - prediction[i].y;
        const double distance_sq = dx * dx + dy * dy;
        if (distance_sq < min_distance_sq) {
            min_distance_sq = distance_sq;
            closest = &prediction[i];
            car.center.x = x;
            car.center.y = y;
            car.rotation = pose.yaw;
        }
    }
    if (!closest) return;

    OBB box{};
    box.center = *closest;
    box.halfExtents = obs.halfExtents;
    box.rotation = obs.rotation;
    if (!OBBType{}.isOBBColliding(car, box)) return;

    // 每个动态障碍物最多生成一个虚拟静态箱体，绕行方向由横向规划决定。
    box.id = obs.id;
    box.type = static_obs;
    box.obs_status = untreated;
    static_obstacles.push_back(std::move(box));
}
