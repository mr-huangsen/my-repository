#pragma once

#include "point.h"

#include <chrono>
#include <cstddef>
#include <string>

// 每次规划独立持有。-1 表示未执行；各阶段用单调时钟统计墙钟耗时，单位 ms。
struct EmPlanDiagnostics {
    struct Phase {
        double total_ms = -1;
        double prepare_ms = -1;
        double obstacles_ms = -1;
        double dp_ms = -1;
        double qp_ms = -1;
        double output_ms = -1;
    };
    Phase lat, lon;
    double classify_ms = -1;
    double corridor_ms = -1;
    std::size_t static_count = 0, dynamic_count = 0;
    std::size_t static_kept = 0, st_blocks = 0;
    std::string failure;

    LocalTrajectory Fail(const std::string& reason)
    {
        failure = reason;
        return {};
    }
};

// 切换阶段和提前返回都结算当前计时。并行任务由调用线程在汇合点计时。
class PlanTimer {
public:
    using Clock = std::chrono::steady_clock;
    explicit PlanTimer(double& target) : result(&target), start(Clock::now()) {}
    PlanTimer(const PlanTimer&) = delete;
    PlanTimer& operator=(const PlanTimer&) = delete;
    ~PlanTimer() { Finish(Clock::now()); }

    void Next(double& target)
    {
        const auto now = Clock::now();
        Finish(now);
        result = &target;
        start = now;
    }

private:
    void Finish(Clock::time_point now)
    {
        *result = std::chrono::duration<double, std::milli>(now - start).count();
    }

    double* result;
    Clock::time_point start;
};
