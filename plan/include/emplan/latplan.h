#pragma once

#include "emplan/EmplanConfig.h"
#include "emplan/diagnostics.h"
#include "point.h"
#include "common/frenet_change.h"
#include "common/qp_solve.h"
#include "common/sample_curves.h"

#include <algorithm>
#include <cmath>
#include <limits>

// 只生成空间路径。纵向速度、时间戳和动态障碍物让行由后续 ST 阶段处理。
class LatPlan {
public:
    explicit LatPlan(const EmPlanConfig& config) : config_(config) {}

    // 与 Lattice 共用输入顺序和地图坐标系，失败时返回空路径。
    LocalTrajectory Run(const Position& start_point, const LocalTrajectory& ref_line,
                        const LocalTrajectory& left_bound, const LocalTrajectory& right_bound,
                        const ObstacleGroup& obstacles, EmPlanDiagnostics* diagnostics = nullptr) const;

private:
    EmPlanConfig config_;
};
