#include "emplan/emplan.h"

#include <tbb/global_control.h>
#include <chrono>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace {
void Require(bool valid, const char* message)
{
    if (!valid) throw std::runtime_error(message);
}

LocalTrajectory Line(double y)
{
    LocalTrajectory line;
    for (int i = 0; i <= 80; ++i) {
        auto& point = line.emplace_back();
        point.x = i;
        point.y = y;
    }
    return line;
}

Obstacle Box(double x, double y)
{
    Obstacle box{};
    box.center.x = x;
    box.center.y = y;
    box.halfExtents.x = box.halfExtents.y = 0.5;
    box.type = static_obs;
    return box;
}

void CheckPath(const LocalTrajectory& path, const Position& start)
{
    Require(path.size() > 1, "Missing lateral path");
    Require(std::hypot(path.front().x - start.x, path.front().y - start.y) < 1e-4,
            "Start position changed");
    for (std::size_t i = 0; i < path.size(); ++i) {
        const auto& p = path[i];
        Require(std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.yaw) &&
                std::isfinite(p.cur) && std::isfinite(p.l_ds) && std::isfinite(p.l_dds),
                "Non-finite path");
        if (i == 0) continue;
        const auto& prev = path[i - 1];
        const double ds = p.s - prev.s;
        Require(ds > 0 && std::abs(p.l_ds - prev.l_ds - ds * (prev.l_dds + p.l_dds) / 2) < 3e-4 &&
                std::abs(p.l - prev.l - ds * prev.l_ds - ds * ds * (2*prev.l_dds + p.l_dds) / 6) < 3e-4,
                "Broken QP continuity");
    }
}

ObstacleGroup RoadScene()
{
    auto curb = Box(30, 3.15);
    curb.halfExtents.x = 30;
    curb.halfExtents.y = 0.15;
    auto other_curb = curb;
    other_curb.center.y = -3.15;
    return {curb, other_curb, Box(12.152, 1.014), Box(37.387, -0.939)};
}

void CheckParallelPlanning(bool benchmark)
{
    EmPlanner planner(EmPlanConfig{});
    Position start{};
    start.x = 3;
    start.v = 2.7;
    start.time = 1'000'000;
    LocalTrajectory line, left, right;
    for (int i = 0; i <= 150; ++i) {
        Position p{};
        p.x = i * 0.2;
        line.push_back(p);
        p.y = 3;
        left.push_back(p);
        p.y = -3;
        right.push_back(p);
    }
    // 空路、路缘和静态箱体叠加一个/多个横穿障碍物。
    for (int moving : {0, 1, 8}) {
        auto scene = moving ? RoadScene() : ObstacleGroup{};
        for (int i = 0; i < moving; ++i) {
            auto box = Box(19 + i, 2 + i);
            box.type = dynamic_obs;
            box.velocity.y() = -0.5;
            scene.push_back(box);
        }
        LocalTrajectory baseline;
        for (int threads : {1, 4}) {
            tbb::global_control limit(tbb::global_control::max_allowed_parallelism, threads);
            std::vector<double> elapsed;
            for (int run = -1; run < (benchmark ? 100 : 2); ++run) {
                const auto begin = std::chrono::steady_clock::now();
                auto path = planner.run(start, line, left, right, scene, {});
                const auto dt = std::chrono::steady_clock::now() - begin;
                if (run >= 0) elapsed.push_back(std::chrono::duration<double, std::milli>(dt).count());
                Require(!path.empty(), "Parallel planning failed");
                if (baseline.empty()) baseline = path;
                Require(path.size() == baseline.size(), "Parallel trajectory length changed");
                for (std::size_t j = 0; j < path.size(); ++j) {
                    const auto& a = path[j];
                    const auto& b = baseline[j];
                    // OSQP 自适应更新间隔与耗时有关，同一线程重复求解也可能有浮点误差。
                    const auto near = [](double x, double y) { return std::abs(x - y) <= 1e-5; };
                    Require(a.time == b.time && near(a.s, b.s) && near(a.x, b.x) && near(a.y, b.y) &&
                            near(a.yaw, b.yaw) && near(a.cur, b.cur) && near(a.v, b.v) &&
                            near(a.a, b.a) && near(a.s_ddd, b.s_ddd), "Parallel trajectory changed");
                }
            }
            if (benchmark) {
                std::sort(elapsed.begin(), elapsed.end());
                std::cout << scene.size() << " obstacles, " << threads << " thread(s), median "
                          << elapsed[50] << " ms, p95 " << elapsed[95] << " ms\n";
            }
        }
    }
}

void CheckSpeedGrid()
{
    EmPlanConfig config;
    auto path = Line(0);
    path.front().time = 1'000'000;
    // 6 s 内有 60 段 QP 曲线，每段包含 5 个控制周期。起点和终点都应保留。
    const auto result = LonPlan(config).Run(path, {});
    Require(result.size() == 301 && result.front().time == path.front().time &&
            result.back().time == path.front().time + 6'000'000, "QP horizon changed");
    bool changed_inside_dp = false;
    for (int i = 0; i < 60; ++i) {
        const auto& start = result[5*i];
        const auto& end = result[5*(i+1)];
        Require(end.time - start.time == 100'000 &&
                std::abs(end.a - start.a - 0.1 * start.s_ddd) < 1e-6, "Wrong QP interval");
        for (int j = 1; j < 5; ++j) {
            Require(result[5*i+j].s_ddd == start.s_ddd, "Jerk changed inside a QP interval");
        }
        if (i % 5 != 0 && std::abs(start.s_ddd - result[5*i-1].s_ddd) > 1e-4) changed_inside_dp = true;
    }
    Require(changed_inside_dp, "QP still uses the coarse DP grid");

    // QP 步长 0.15 s 与障碍物时间片 0.1 s 不对齐，仍须保留跟车约束。
    config.lon.qp_point_size = 40;
    auto lead = Box(6, 0);
    lead.type = dynamic_obs;
    lead.velocity.x() = 0.5;
    const auto following = LonPlan(config).Run(path, {lead});
    Require(following.size() == result.size(), "Changing QP grid changed control point count");
    for (const auto& p : following) {
        const double t = (p.time - path.front().time) * 1e-6;
        Require(p.s + config.vehicle.frontExtent() + config.lon.buffer_s <=
                lead.center.x + t * lead.velocity.x() - lead.halfExtents.x, "Lost ST block after interpolation");
    }
    config.lon.qp_point_size = 0;
    Require(LonPlan(config).Run(path, {}).empty(), "Invalid QP point count accepted");
}

void RunTests()
{
    CheckSpeedGrid();
    EmPlanConfig config;
    // 长参考线回归用例显式设置 60 m 视距，集成测试使用实际的 20 m 配置。
    auto long_range = config;
    long_range.lat.dp.cols = 6;
    long_range.lat.dp.sample_s = 10;
    long_range.lat.qp.size = 60;
    LatPlan planner(long_range);
    Position start{};
    start.x = 3;
    start.time = 1'000'000;
    auto line = Line(0), left = Line(4), right = Line(-4);
    auto path = planner.Run(start, line, left, right, {});
    CheckPath(path, start);
    Require(path.size() == 60 && std::abs(path.back().s - 63) < 1e-6, "Unexpected horizon");
    for (const auto& p : path) Require(std::abs(p.y) < 1e-6, "Straight path drifted");

    auto obstacle = Box(21.3, 0);
    obstacle.rotation = 0.45;
    for (const auto side : {handled_left, handled_right, untreated}) {
        obstacle.obs_status = side;
        path = planner.Run(start, line, left, right, {obstacle});
        CheckPath(path, start);
        for (const auto& p : path) {
            Require(std::abs(p.y) < 3.2, "Road bound violated");
            if (std::abs(p.x - obstacle.center.x) < 0.7) {
                const double projected = 0.5 * (std::cos(obstacle.rotation) + std::sin(obstacle.rotation));
                Require(std::abs(p.l) >= projected + config.vehicle.width / 2 + 0.1 - 1e-4,
                        "Rotated obstacle footprint ignored");
                if (side == handled_left) Require(p.l > 0, "Left decision lost");
                if (side == handled_right) Require(p.l < 0, "Right decision lost");
            }
        }
    }
    auto wall = Box(18, 0);
    wall.halfExtents.y = 5;
    Require(planner.Run(start, line, left, right, {wall}).empty(), "Blocked road accepted");
    Require(planner.Run(start, line, left, right, {Box(3, 0)}).empty(), "Occupied start accepted");
    Require(planner.Run(start, {}, left, right, {}).empty(), "Empty reference accepted");
    Require(planner.Run(start, line, {}, right, {}).empty(), "Missing boundary accepted");
    Require(planner.Run(start, line, right, left, {}).empty(), "Inverted bounds accepted");
    auto moving = Box(3, 0);
    moving.type = dynamic_obs;
    moving.velocity.y() = 1;
    CheckPath(planner.Run(start, line, left, right, {moving}), start);

    auto short_line = LocalTrajectory{line[3], line[3], line[4]};
    path = planner.Run(start, short_line, left, right, {});
    CheckPath(path, start);
    Require(path.size() == 2 && std::abs(path.back().x - 4) < 1e-6, "Short road exceeded");
    Require(planner.Run(start, {line[3], line[3]}, left, right, {}).empty(), "Duplicate knots accepted");
    for (auto* edge : {&line, &left, &right}) {
        for (auto& p : *edge) p.y += 0.002 * (p.x - 3) * (p.x - 3);
    }
    path = planner.Run(start, line, left, right, {});
    CheckPath(path, start);
    Require(path.back().y > 5 && path[15].cur > 0, "Curved road not followed");

    line = Line(0);
    left = Line(4);
    right = Line(-4);
    EmPlanner em(config);
    const auto result = em.run(start, line, left, right, {obstacle}, {});
    Require(result.size() > 2 && result.front().time == start.time && result.back().v > 0,
            "Missing timed trajectory");
    for (std::size_t i = 1; i < result.size(); ++i) {
        Require(std::abs(static_cast<double>(result[i].time - result[i-1].time) - 20000) <= 1 &&
                std::isfinite(result[i].v) && std::isfinite(result[i].a), "Invalid control interval");
    }
    // 同一个动态箱体改变报文尺寸后，横向重叠和纵向跟车距离都应随之改变。
    auto lead = Box(9, 1.4);
    lead.type = dynamic_obs;
    lead.velocity.x() = 0.5;
    const auto clear = em.run(start, line, left, right, {lead}, {});
    lead.halfExtents.y = 0.8;
    const auto following = em.run(start, line, left, right, {lead}, {});
    lead.halfExtents.x = 1.5;
    const auto longer = em.run(start, line, left, right, {lead}, {});
    Require(!clear.empty() && !following.empty() && !longer.empty(), "Missing ST trajectory");
    Require(clear.back().s > following.back().s + 1 && following.back().s > longer.back().s + 0.5,
            "ST did not use obstacle dimensions");
    for (const auto& point : longer) {
        const double t = (point.time - start.time) * 1e-6;
        Require(point.x + config.vehicle.frontExtent() + config.lon.buffer_s <=
                lead.center.x + lead.velocity.x() * t - lead.halfExtents.x,
                "ST crossed the moving obstacle");
    }
    lead.halfExtents.x = 0;
    Require(em.run(start, line, left, right, {lead}, {}).empty(), "Invalid dynamic dimensions accepted");
    lead.type = static_obs;
    Require(em.run(start, line, left, right, {lead}, {}).empty(), "Invalid static dimensions accepted");

    // straight_road.sdf 中的路缘和两处静态箱体，验证当前仿真场景的起步及再次拼接。
    const auto scene = RoadScene();
    const auto first = em.run(start, line, Line(3), Line(-3), scene, {});
    Require(first.size() > 6, "Simulated road start failed");
    const auto second = em.run(first[5], line, Line(3), Line(-3), scene, first);
    Require(!second.empty() && second.front().time == first[5].time, "Replanning failed");
    auto state = first[5];
    auto previous = first;
    for (int i = 0; i < 200 && state.x < 42; ++i) {
        auto timed = em.run(state, line, Line(3), Line(-3), scene, previous);
        if (timed.size() < 6) {
            std::cerr << "Failed at x=" << state.x << ", y=" << state.y << ", v=" << state.v
                      << ", a=" << state.a << ", yaw=" << state.yaw << ", cur=" << state.cur
                      << " trajectory size=" << timed.size() << '\n';
            throw std::runtime_error("Simulated road replanning failed");
        }
        state = timed[5];
        previous = std::move(timed);
    }
    Require(state.x >= 42, "Did not pass both obstacles");
    // 同一份诊断对象连续复用，上一帧的计时和失败原因不能泄漏到下一帧。
    EmPlanDiagnostics d;
    wall.id = "wall";
    Require(em.run(start, line, left, right, {wall}, {}, &d).empty() &&
            d.failure.find("lat.corridor blocked obs=wall") == 0 && d.lat.dp_ms >= 0 &&
            d.corridor_ms >= 0 && d.lat.qp_ms == -1 && d.lon.total_ms == -1,
            "Missing blocked corridor diagnostics");
    Require(em.run(start, line, left, right, {Box(3, 0)}, {}, &d).empty() &&
            d.failure.find("lat.qp OSQP status=") == 0 && d.failure.find("pri_res=") != std::string::npos &&
            d.failure.find("start_conflict=reference") != std::string::npos &&
            d.lat.qp_ms >= 0 && d.lon.total_ms == -1, "Missing OSQP diagnostics");
    Require(em.run(start, line, left, right, {moving}, {}, &d).empty() &&
            d.failure.find("lon.dp no reachable state col=1 ") == 0 &&
            d.failure.find("rejected_collision=") != std::string::npos &&
            d.lon.dp_ms >= 0 && d.lon.qp_ms == -1 && d.st_blocks > 0,
            "Missing dynamic collision diagnostics");
    Require(!em.run(start, line, left, right, {}, {}, &d).empty() && d.failure.empty() &&
            d.static_count == 0 && d.dynamic_count == 0 && d.st_blocks == 0 && d.classify_ms >= 0 &&
            d.lat.total_ms >= d.lat.dp_ms && d.lat.qp_ms >= 0 && d.lat.output_ms >= 0 &&
            d.lon.total_ms >= d.lon.dp_ms && d.lon.qp_ms >= 0 && d.lon.output_ms >= 0,
            "Incomplete or stale timing on recovery");
}
}  // namespace

int main(int argc, char** argv)
{
    try {
        RunTests();
        CheckParallelPlanning(argc > 1 && std::string(argv[1]) == "--benchmark");
        std::cout << "PASS: EM SL/ST planning, obstacle geometry, following and replanning\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
