//单车道emplan
//分别进行SL规划与ST规划迭代运行与ST管理动态障碍物，SL管理静态障碍物两种模式。
//先运行静态障碍物的SL规划，获取到静态障碍物的最优路径后，再运行ST规划，获取到动态障碍物的最优速度。
//在ST规划中，动态障碍物的预测轨迹是通过匀速模型进行预测的

#pragma once

#include "emplan/latplan.h"
#include "emplan/lonplan.h"
class EmPlanner {
public:
    EmPlanner(const EmPlanConfig& config);    

    LocalTrajectory run(const Position& start, const LocalTrajectory& reference,
                        const LocalTrajectory& left, const LocalTrajectory& right,
                        const ObstacleGroup& obstacles, const LocalTrajectory& last_trajectory,
                        EmPlanDiagnostics* diagnostics = nullptr, bool iteration_mode = false);

private:
    static LocalTrajectory predict_path(const Obstacle& obs, const LocalTrajectory& last_trajectory,
                                        std::uint64_t start_time);
    void check_collision(const LocalTrajectory& last_trajectory, const LocalTrajectory& prediction,
                         const Obstacle& obs, ObstacleGroup& static_obstacles) const;

    VehicleParam vehicle;
    std::shared_ptr<LatPlan> lateral = nullptr;
    std::shared_ptr<LonPlan> longitudinal = nullptr;  
};
