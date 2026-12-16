#include "lattic_plan/lattic_plan.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

void Require(bool condition, const char* message)
{
    if (!condition) throw std::runtime_error(message);
}

LatticConfig Configuration()
{
    LatticConfig config{};
    config.sample_type = 0;
    config.MAX_SPEED = 10;
    config.MAX_ACCEL = 10;
    config.MAX_CURVATURE = 10;
    config.MAX_ROAD_WIDTH = 0;
    config.D_ROAD_W = 1;
    config.DT = 0.1;
    config.MINT = config.MAXT = 3;
    config.SMALL_SPEED = config.TARGET_SPEED = 1;
    config.D_T_S = 1;
    config.KJ = config.KT = config.KDE = config.KSE = config.KLAT = config.KLON = 1;
    return config;
}

Frenet_path StraightPath(const std::vector<double>& times, const std::vector<double>& positions)
{
    Frenet_path path;
    const auto n = static_cast<Eigen::Index>(times.size());
    path.t = Eigen::Map<const Eigen::VectorXd>(times.data(), n);
    path.s = Eigen::Map<const Eigen::VectorXd>(positions.data(), n);
    path.x = path.s;
    path.y = path.d = path.yaw = Eigen::VectorXd::Zero(n);
    return path;
}

LocalTrajectory Reference(Spline2D& road)
{
    LocalTrajectory line;
    for (double s = road.s.front(); s < road.s.back(); s += 0.2) {
        const auto xy = road.CalcPosition(s);
        Position point;
        point.x = xy.first;
        point.y = xy.second;
        point.s = s;
        line.push_back(point);
    }
    const auto xy = road.CalcPosition(road.s.back());
    Position last;
    last.x = xy.first;
    last.y = xy.second;
    last.s = road.s.back();
    line.push_back(last);
    return line;
}

Obstacle Box(ObsType type, double x, double y, double vx = 0, double vy = 0)
{
    Obstacle box{};
    box.id = "test_box";
    box.type = type;
    box.center.x = x;
    box.center.y = y;
    box.rotation = 0;
    box.halfExtents.x = box.halfExtents.y = 0.4;
    box.velocity = Eigen::Vector3d(vx, vy, 0);
    return box;
}

int main()
{
    try {
        Frenet_plan planner(Configuration(), 0.02);
        Spline2D road({0.0, 10.0, 20.0, 30.0}, {0.0, 0.0, 0.0, 0.0});
        const auto reference = Reference(road);
        std::vector<double> times, positions;
        for (int i = 0; i <= 100; ++i) {
            times.push_back(i * 0.1);
            positions.push_back(i * 0.1);
        }
        auto path = StraightPath(times, positions);
        Require(!planner.check_collision(path, {Box(static_obs, 5, 0)}), "Static OBB collision missed");
        Require(planner.check_collision(path, {Box(static_obs, 5, 3)}), "Static off-path obstacle rejected");
        Require(!planner.check_collision(path, {Box(unknown_obs, 5, 0, 10, 0)}), "Unknown type lost static fallback");
        Require(!planner.check_collision(path, {Box(dynamic_obs, 5, 5, 0, -1)}, reference), "Crossing collision missed");
        auto late = Box(dynamic_obs, 5, 5, 0, -0.25);
        late.acceleration = Eigen::Vector3d(0, -100, 0);
        Require(planner.check_collision(path, {late}, reference), "Different-time crossing or constant-velocity model incorrect");
        Require(planner.check_collision(path, {Box(dynamic_obs, 5, 0, 0, 1)}, reference), "Obstacle that clears path rejected");
        Require(planner.check_collision(path, {Box(dynamic_obs, 0, 1.5, 1, 0)}, reference), "Lateral separation ignored");
        Require(!planner.check_collision(path, {Box(static_obs, 5, 3), Box(dynamic_obs, 5, 5, 0, -1)}, reference), "Mixed obstacle collision missed");

        auto irregular = StraightPath({0, 1, 4}, {0, 4, 8});
        Require(!planner.check_collision(irregular, {Box(dynamic_obs, 4, 3, 0, -3)}, reference), "Explicit sample times ignored");
        auto hold = StraightPath({0, 0.1, 0.2}, {0, 0, 0});
        auto delayed = Box(dynamic_obs, 3, 0, -3, 0);
        delayed.observation_time = 0;
        Require(planner.check_collision(hold, {delayed}, reference), "Missing time origin should use trajectory-relative prediction");
        Require(!planner.check_collision(hold, {delayed}, reference, 1'000'000), "Observation age or zero timestamp ignored");
        auto newer = Box(dynamic_obs, 0, 0, -3, 0);
        newer.observation_time = 2'000'000;
        Require(planner.check_collision(hold, {newer}, reference, 1'000'000), "Newer observation not aligned to trajectory start");
        // 参考点到车头约 0.854 m、到车尾约 1.257 m，障碍物半长 0.4 m。
        Require(!planner.check_collision(hold, {Box(dynamic_obs, 1.2, 0, 0.1, 0)}, reference), "Front overlap missed");
        Require(planner.check_collision(hold, {Box(dynamic_obs, 1.4, 0, 0.1, 0)}, reference), "Front overhang incorrect");
        Require(!planner.check_collision(hold, {Box(dynamic_obs, -1.6, 0, 0.1, 0)}, reference), "Rear overlap missed");
        auto rotated = Box(dynamic_obs, 0, 2, 0, 0.1);
        rotated.halfExtents.x = 2;
        rotated.halfExtents.y = 0.1;
        rotated.rotation = 1.57079632679;
        Require(!planner.check_collision(hold, {rotated}, reference), "Rotated obstacle footprint ignored");
        Require(!planner.check_collision(hold, {Box(dynamic_obs, 0, 0, 0.1, 0)}), "Dynamic obstacle accepted without reference line");
        auto bad_times = hold;
        bad_times.t(1) = bad_times.t(0);
        Require(!planner.check_collision(bad_times, {delayed}, reference), "Duplicate sample time accepted");
        auto bad_motion = delayed;
        bad_motion.velocity.x() = std::numeric_limits<double>::quiet_NaN();
        Require(!planner.check_collision(hold, {bad_motion}, reference), "Non-finite velocity accepted");
        Require(planner.check_collision(Frenet_path{}, {}), "Empty environment rejected");
        Require(!planner.check_collision(Frenet_path{}, {Box(static_obs, 0, 0)}), "Empty trajectory indexed");

        Spline2D curved({0.0, 5.0, 10.0, 15.0}, {0.0, 1.0, 3.0, 6.0});
        auto curved_reference = Reference(curved);
        auto curved_path = StraightPath({0, 1, 2, 3, 4}, {2, 4, 6, 8, 10});
        for (Eigen::Index i = 0; i < curved_path.s.size(); ++i) {
            const auto xy = curved.CalcPosition(curved_path.s(i));
            curved_path.x(i) = xy.first;
            curved_path.y(i) = xy.second;
            curved_path.yaw(i) = curved.CalcYaw(curved_path.s(i));
        }
        auto crossing = Box(dynamic_obs, curved_path.x(2) - 0.8, curved_path.y(2) + 0.4, 0.4, -0.2);
        Require(!planner.check_collision(curved_path, {crossing}, curved_reference), "Curved reference collision missed");
        for (auto& point : curved_reference) point.s += 100;
        curved_path.s.array() += 100;
        Require(!planner.check_collision(curved_path, {crossing}, curved_reference), "Reference s origin not respected");

        // Reuse the reference sampled by generate_target_course through the real selection chain.
        std::vector<double> route_x = {0, 10, 20, 30}, route_y = {0, 0, 0, 0};
        auto course = planner.generate_target_course(route_x, route_y);
        auto& spline = std::get<4>(course);
        const auto& shared_reference = planner.smooth_path;
        Require(!shared_reference.empty() && shared_reference.front().s == spline.s.front() &&
                shared_reference.back().s == spline.s.back(), "Shared reference endpoints missing");
        for (std::size_t i = 0; i < shared_reference.size(); ++i) {
            const auto& point = shared_reference[i];
            const auto xy = spline.CalcPosition(point.s);
            Require(point.x == xy.first && point.y == xy.second &&
                    (i == 0 || point.s > shared_reference[i - 1].s), "Shared reference s/XY not aligned with spline");
        }
        LocalTrajectory left(2), right(2);
        left[0].x = right[0].x = 0;
        left[1].x = right[1].x = 30;
        for (auto& point : left) point.y = 10;
        for (auto& point : right) point.y = -10;
        const auto sample = [&] { return planner.SpatialDomainSamplingPaths(5, 1, 0, 0, 0, 0); };
        auto selected = planner.get_optimal_path(sample(), spline, left, right, {Box(dynamic_obs, 6, 2, 0, 2)}, shared_reference);
        Require(selected.valid && selected.t.size() == selected.x.size() && selected.x.size() > 0,
                "Selection did not preserve times or clear moving obstacle");
        auto rejected = planner.get_optimal_path(sample(), spline, left, right, {Box(dynamic_obs, 6, 2, 0, -2)}, shared_reference);
        Require(!rejected.valid, "Selection ignored dynamic SLT collision");
        std::cout << "PASS: static OBB, dynamic SLT, crossing times, constant velocity, observation timestamps, rotated footprints, curved references, selection integration\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
