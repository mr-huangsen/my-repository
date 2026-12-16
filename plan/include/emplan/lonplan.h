#pragma once

#include "emplan/EmplanConfig.h"
#include "emplan/diagnostics.h"
#include "point.h"
#include "common/frenet_change.h"
#include "common/qp_solve.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>
#include <tuple>
#include <utility>
#include <vector>

class LonPlan {
public:
    explicit LonPlan(const EmPlanConfig& config) : config_(config) {}

    // path.front() 提供起始 v、a、time（微秒）。输出的 s 从该路径首点起算。
    // 仅处理动态障碍物，无可行速度曲线时返回空轨迹。
    LocalTrajectory Run(const LocalTrajectory& path, const ObstacleGroup& obstacles, EmPlanDiagnostics* diagnostics = nullptr) const;

private:
    EmPlanConfig config_;
};
