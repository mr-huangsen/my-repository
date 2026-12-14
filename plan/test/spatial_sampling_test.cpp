#include "lattic_plan/lattic_plan.hpp"
#include <tbb/global_control.h>
#include <algorithm>
#include <array>
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <string>

using PathQueue = std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>;

// Serial reference preserves the original sampler for deterministic regression checks.
PathQueue SerialSampling(const LatticConfig& config, double s0, double c_speed, double c_accel,
                         double c_d, double c_d_d, double c_d_dd){
    const auto MAX_ROAD_WIDTH = config.MAX_ROAD_WIDTH;
    const auto D_ROAD_W = config.D_ROAD_W;
    const auto SMALL_SPEED = config.SMALL_SPEED;
    const auto MAX_SPEED = config.MAX_SPEED;
    const auto D_T_S = config.D_T_S;
    const auto MINT = config.MINT;
    const auto MAXT = config.MAXT;
    const auto DT = config.DT;
    const auto KEFF = config.KEFF;
    const auto MAX_ACCEL = config.MAX_ACCEL;
    const auto TARGET_SPEED = config.TARGET_SPEED;
    const auto KJ = config.KJ;
    const auto KT = config.KT;
    const auto KJD = config.KJD;
    const auto KS = config.KS;
    const auto KDE = config.KDE;
    const auto KSE = config.KSE;
    const auto KLAT = config.KLAT;
    const auto KLON = config.KLON;
    std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost> frenet_paths;
    //  generate path to each offset goal
    
    for(double di = 0.0 - MAX_ROAD_WIDTH; di <= MAX_ROAD_WIDTH; di += D_ROAD_W){

        for(double tv = SMALL_SPEED; tv <= MAX_SPEED ; tv += D_T_S){           

            // (Velocity keeping)巡航，包含超车和跟车
            for(double Ti = MINT; Ti <= MAXT; Ti += 1){
                
                Frenet_path fp = Frenet_path();

                fp.trajectory_type = TrajectoryType::Cruise;  

                fp.t.resize(static_cast<int> (ceil(Ti/DT)));

                fp.d.resize(static_cast<int> (ceil(Ti/DT)));
                fp.d_d.resize(static_cast<int> (ceil(Ti/DT)));
                fp.d_dd.resize(static_cast<int> (ceil(Ti/DT)));
                fp.d_ddd.resize(static_cast<int> (ceil(Ti/DT)));
                fp.s.resize(static_cast<int> (ceil(Ti/DT)));
                fp.s_d.resize(static_cast<int> (ceil(Ti/DT)));
                fp.s_dd.resize(static_cast<int> (ceil(Ti/DT)));
                fp.s_ddd.resize(static_cast<int> (ceil(Ti/DT)));
                              
                for(auto i_t = std::make_pair(0, 0.0); i_t.first < static_cast<int>(ceil(Ti/DT)) && i_t.second < Ti; ++i_t.first, i_t.second += DT) {
                    fp.t(i_t.first) = i_t.second;
                }
                auto lon_qp = quartic_polynomial(s0, c_speed, c_accel, tv, 0.0, Ti);
                // std::cout << "fp.t.size(): " << fp.t.size() << std::endl;
                // double s_end = fp.s(fp.t.size()-1);
                // double s_end = lon_qp.calc_point(fp.t(fp.t.size()-1));
                double s_end = lon_qp.calc_point(Ti);

                auto lat_qp = quintic_polynomial(c_d, c_d_d, c_d_dd, di, 0.0, 0.0, s0, s_end);

                for(int i = 0; i < fp.t.size(); ++i)
                {
                    double ss = lon_qp.calc_point(fp.t(i));
                    fp.s(i) = ss;
                    fp.s_d(i) = lon_qp.calc_first_derivative(fp.t(i));
                    fp.s_dd(i) = lon_qp.calc_second_derivative(fp.t(i));
                    fp.s_ddd(i) = lon_qp.calc_third_derivative(fp.t(i));

                    fp.d(i) = lat_qp.calc_point(ss);
                    fp.d_d(i) = lat_qp.calc_first_derivative(ss);
                    fp.d_dd(i) = lat_qp.calc_second_derivative(ss);
                    fp.d_ddd(i) = lat_qp.calc_third_derivative(ss);
                }
                
                auto Jp = (fp.d_ddd.array() * fp.d_ddd.array()).matrix().sum();
                auto Js = (fp.s_ddd.array() * fp.s_ddd.array()).matrix().sum();
                auto Jd = (fp.d.array() * fp.d.array()).matrix().sum();

                // auto c_centripetal_acc = KCAC * (fp.d_d.array().abs() * fp.s_d.array().abs()).matrix().sum();
                auto c_eff = KEFF * pow((MAX_ACCEL - fp.s_dd.array().abs().maxCoeff()),2);
                // square of diff from target speed
                auto ds = pow((TARGET_SPEED - fp.s_d[fp.s_d.size() - 1]),2);
                auto dd = pow(fp.d[fp.d.size() -1], 2);

                fp.cd = KJ * Jp + KT * Ti + KJD * Jd + KDE * dd;
                const double progress = fp.s.tail(1)(0) - fp.s(0);
                fp.cv = KJ * Js + KT * Ti + KSE * ds + c_eff + KS * (10.0 / progress);
                fp.cf = KLAT * fp.cd + KLON * fp.cv;

                fp.lat_line.set_param(lat_qp.a0, lat_qp.a1, lat_qp.a2, lat_qp.a3, lat_qp.a4, lat_qp.a5);
                fp.lon_line_4.set_param(lon_qp.a0, lon_qp.a1, lon_qp.a2, lon_qp.a3, lon_qp.a4);
                
                frenet_paths.push(fp);
            }
        }
    }
    return frenet_paths;
}


void Require(bool condition, const std::string& message)
{
    if (!condition) throw std::runtime_error(message);
}

LatticConfig Configuration()
{
    LatticConfig config{};
    config.sample_type = 0;
    config.MAX_SPEED = 3.0;
    config.MAX_SPEED_LAT = 100.0;
    config.MAX_ACCEL = 10.0;
    config.MAX_CURVATURE = 4.0;
    config.MAX_ROAD_WIDTH = 5.0;
    config.D_ROAD_W = 1.0;
    config.DT = 0.1;
    config.MINT = 2.0;
    config.MAXT = 8.0;
    config.DTIME = 1.0;
    config.SMALL_SPEED = 0.3;
    config.TARGET_SPEED = 1.5;
    config.D_T_S = 0.3;
    config.DS = 5.0;
    config.MINS = 5.0;
    config.MAXS = 15.0;
    config.KJ = 0.1;
    config.KT = 0.1;
    config.KJD = 200.0;
    config.KS = 10.0;
    config.KDE = 3.0;
    config.KSE = 30.0;
    config.KLAT = 1.0;
    config.KLON = 1.0;
    config.KEFF = 2.0;
    return config;
}

void Compare(PathQueue expected, PathQueue actual)
{
    Require(expected.size() == actual.size(), "Candidate count changed");
    while (!expected.empty()) {
        const auto& a = expected.top();
        const auto& b = actual.top();
        const auto vectors_a = {&a.t, &a.s, &a.s_d, &a.s_dd, &a.s_ddd,
                                &a.d, &a.d_d, &a.d_dd, &a.d_ddd};
        const auto vectors_b = {&b.t, &b.s, &b.s_d, &b.s_dd, &b.s_ddd,
                                &b.d, &b.d_d, &b.d_dd, &b.d_ddd};
        auto other = vectors_b.begin();
        for (const auto* values : vectors_a) {
            const auto* rhs = *other++;
            Require(values->size() == rhs->size() && (values->array() == rhs->array()).all(),
                    "Trajectory data or queue ordering changed");
        }
        Require(a.cd == b.cd && a.cv == b.cv && a.cf == b.cf &&
                a.trajectory_type == b.trajectory_type && a.valid == b.valid,
                "Cost or trajectory metadata changed");
        const std::array<double, 17> coefficients_a = {
            a.lat_line.a0, a.lat_line.a1, a.lat_line.a2, a.lat_line.a3, a.lat_line.a4, a.lat_line.a5,
            a.lon_line_4.a0, a.lon_line_4.a1, a.lon_line_4.a2, a.lon_line_4.a3, a.lon_line_4.a4,
            a.lon_line_5.a0, a.lon_line_5.a1, a.lon_line_5.a2, a.lon_line_5.a3, a.lon_line_5.a4, a.lon_line_5.a5};
        const std::array<double, 17> coefficients_b = {
            b.lat_line.a0, b.lat_line.a1, b.lat_line.a2, b.lat_line.a3, b.lat_line.a4, b.lat_line.a5,
            b.lon_line_4.a0, b.lon_line_4.a1, b.lon_line_4.a2, b.lon_line_4.a3, b.lon_line_4.a4,
            b.lon_line_5.a0, b.lon_line_5.a1, b.lon_line_5.a2, b.lon_line_5.a3, b.lon_line_5.a4, b.lon_line_5.a5};
        Require(coefficients_a == coefficients_b, "Interpolation coefficients changed");
        expected.pop();
        actual.pop();
    }
}

void Check(const LatticConfig& config)
{
    Frenet_plan planner(config, 0.02);
    const auto reference = SerialSampling(config, 5.0, 0.8, 0.0, 0.15, 0.01, -0.002);
    for (const std::size_t threads : {1, 2, 4}) {
        tbb::global_control limit(tbb::global_control::max_allowed_parallelism, threads);
        for (int repetition = 0; repetition < 2; ++repetition) {
            Compare(reference, planner.SpatialDomainSamplingPaths(5.0, 0.8, 0.0, 0.15, 0.01, -0.002));
        }
    }
}

void CheckDistanceRanking()
{
    auto config = Configuration();
    config.KJ = config.KT = config.KJD = config.KDE = config.KSE = config.KEFF = 0.0;
    config.MAX_ROAD_WIDTH = 1.0;
    config.MAXT = 3.0;
    Position start{};
    start.s = 15.0;
    start.s_d = 0.8;
    for (int mode : {0, 1, 2}) {
        config.sample_type = mode;
        Frenet_plan planner(config, 0.02);
        auto paths = planner.path_sample(start);
        Require(!paths.empty(), "No cruise candidates for distance ranking");
        const double best_progress = paths.top().s.tail(1)(0) - start.s;
        bool has_shorter = false;
        while (!paths.empty()) {
            const auto& path = paths.top();
            const double progress = path.s.tail(1)(0) - start.s;
            Require(std::isfinite(path.cf) && progress <= best_progress + 1e-9,
                    "Distance weight did not prefer greatest progress");
            has_shorter |= progress < best_progress - 1e-9;
            paths.pop();
        }
        Require(has_shorter, "Distance ranking needs different path lengths");
    }
}

void CheckInitialAcceleration()
{
    auto config = Configuration();
    config.MAX_ROAD_WIDTH = 1.0;
    config.MAXT = 3.0;
    Position start{};
    start.s = 5.0;
    start.s_d = 1.0;
    start.l = 0.15;
    start.l_ds = 0.01;
    start.l_dds = -0.002;
    start.l_d = 0.03;
    start.l_dd = -0.04;
    for (int mode : {0, 1, 2}) {
        config.sample_type = mode;
        Frenet_plan planner(config, 0.02);
        for (double accel : {-0.4, 0.3}) {
            start.s_dd = accel;
            auto candidates = planner.path_sample(start);
            Require(!candidates.empty(), "Missing cruise candidates");
            while (!candidates.empty()) {
                auto path = candidates.top();
                Require(path.s(0) == start.s && path.s_d(0) == start.s_d && path.s_dd(0) == accel,
                        "Incorrect longitudinal initial conditions");
                Require(std::abs(path.d(0) - start.l) < 1e-7 &&
                        std::abs(path.d_d(0) - (mode == 2 ? start.l_d : start.l_ds)) < 1e-7 &&
                        std::abs(path.d_dd(0) - (mode == 2 ? start.l_dd : start.l_dds)) < 1e-7,
                        "Incorrect lateral initial conditions");
                auto interpolated = planner.trajectory_interp(path);
                Require(interpolated.s_dd(0) == accel, "Cruise acceleration lost during interpolation");
                candidates.pop();
            }
        }
    }

    config.sample_type = 0;
    config.MAX_ROAD_WIDTH = 0.0;
    Frenet_plan planner(config, 0.02);
    LocalTrajectory road(4), left(4), right(4);
    for (std::size_t i = 0; i < road.size(); ++i) {
        road[i].x = left[i].x = right[i].x = i * 10.0;
        left[i].y = 5.0;
        right[i].y = -5.0;
    }
    Position vehicle{};
    vehicle.time = 0;
    vehicle.x = 5.0;
    vehicle.v = 1.0;
    vehicle.ax = vehicle.a = -0.4;
    const auto first = planner.run(vehicle, road, left, right, {});
    Require(first.size() > 5 && std::abs(first.front().a - vehicle.ax) < 1e-9,
            "Measured acceleration lost in Frenet projection");
    const auto next = planner.run(first[5], road, left, right, {});
    Require(!next.empty() && std::abs(first[5].a) > 1e-6 &&
            std::abs(next.front().a - first[5].a) < 1e-9, "Stitched acceleration changed");
}

void CheckStopping(const LatticConfig& config, double accel = 0.0)
{
    constexpr double speed = 0.8, start_s = 5.0, stop_s = 7.0;
    Frenet_plan planner(config, 0.02);
    PathQueue reference;
    {
        tbb::global_control limit(tbb::global_control::max_allowed_parallelism, 1);
        reference = planner.SpatialDomainSamplingPaths(start_s, speed, accel, 0.15, 0.01, -0.002, stop_s, true);
    }
    Require(!reference.empty(), "No stopping candidates");
    for (const std::size_t threads : {2, 4}) {
        tbb::global_control limit(tbb::global_control::max_allowed_parallelism, threads);
        Compare(reference, planner.SpatialDomainSamplingPaths(start_s, speed, accel, 0.15, 0.01, -0.002, stop_s, true));
    }
    Spline2D road({0.0, 10.0, 20.0}, {0.0, 0.0, 0.0});
    while (!reference.empty()) {
        auto path = reference.top();
        reference.pop();
        Require(path.trajectory_type == TrajectoryType::Stop, "Cruise candidate in stopping mode");
        const auto last = path.t.size() - 1;
        const double duration = path.t(last);
        Require(std::abs(path.s(0) - start_s) < 1e-8 && std::abs(path.s_d(0) - speed) < 1e-8 &&
                std::abs(path.s_dd(0) - accel) < 1e-8, "Stopping initial boundary changed");
        Require(std::abs(path.d(0) - 0.15) < 1e-7 && std::abs(path.d_d(0) - 0.01) < 1e-7 &&
                std::abs(path.d_dd(0) + 0.002) < 1e-7, "Stopping lateral initial boundary changed");
        Require(path.s(last) == stop_s && path.s_d(last) == 0 && path.s_dd(last) == 0,
                "Stopping endpoint missing or not stationary");
        Require(std::abs(path.lon_line_5.calc_point(duration) - stop_s) < 1e-8 &&
                std::abs(path.lon_line_5.calc_first_derivative(duration)) < 1e-8 &&
                std::abs(path.lon_line_5.calc_second_derivative(duration)) < 1e-8,
                "Stopping polynomial boundary incorrect");
        Require(path.s.allFinite() && path.d.allFinite() && std::isfinite(path.cf) &&
                path.s_d.minCoeff() >= -1e-8 && path.s.maxCoeff() <= stop_s + 1e-8,
                "Stopping candidate reverses, overshoots, or has non-finite data");
        auto interpolated = planner.trajectory_interp(path);
        const auto end = interpolated.s.size() - 1;
        Require(interpolated.valid && interpolated.trajectory_type == TrajectoryType::Stop &&
                std::abs(interpolated.s_dd(0) - accel) < 1e-8 &&
                interpolated.t(end) == duration && interpolated.s(end) == stop_s &&
                interpolated.s_d(end) == 0 && interpolated.s_dd(end) == 0,
                "Interpolation dropped stopping endpoint or metadata");
        for (Eigen::Index i = 1; i < interpolated.t.size(); ++i) {
            Require(interpolated.t(i) > interpolated.t(i - 1) &&
                    interpolated.t(i) - interpolated.t(i - 1) <= 0.02 + 1e-10 &&
                    interpolated.s(i) + 1e-8 >= interpolated.s(i - 1),
                    "Stopping interpolation has invalid intervals or reverses");
        }
        Require(planner.calc_global_paths(interpolated, road), "Stopping global conversion failed");
        Require(interpolated.v(end) == 0 && interpolated.a(end) == 0,
                "Final Cartesian stopping speed/acceleration is not zero");
    }
}

void CheckStoppingEdges()
{
    auto config = Configuration();
    Frenet_plan planner(config, 0.02);
    Require(planner.SpatialDomainSamplingPaths(5, 0.8, 0, 0, 0, 0, 4, true).empty(), "Accepted stop behind vehicle");
    Require(planner.SpatialDomainSamplingPaths(5, 0.8, 0, 0, 0, 0, 5, true).empty(), "Moving at stop point accepted");
    Require(planner.SpatialDomainSamplingPaths(5, 0.8, 0, 0, 0, 0, 5.01, true).empty(), "Accepted reversing stop polynomial");
    Require(planner.SpatialDomainSamplingPaths(5, 0, -0.4, 0, 0, 0, 7, true).empty(),
            "Negative initial acceleration from rest causes reversal");
    auto stationary = planner.SpatialDomainSamplingPaths(5, 0, 0, 0.15, 0, 0, 5, true);
    Require(!stationary.empty(), "No stationary holding trajectory");
    while (!stationary.empty()) {
        auto path = stationary.top();
        stationary.pop();
        Require((path.s.array() == 5).all() && (path.d.array() == 0.15).all() &&
                path.s_d.isZero() && path.s_dd.isZero(), "Stationary hold moved vehicle");
        const auto interpolated = planner.trajectory_interp(path);
        Require(interpolated.s_d.isZero() && interpolated.s_dd.isZero() &&
                (interpolated.s.array() == 5).all(), "Stationary hold interpolation moved vehicle");
    }
    config.MAX_SPEED = config.SMALL_SPEED - 0.1;
    CheckStopping(config); // Stopping does not depend on a non-empty cruise speed grid.
    config.MAXT = config.MINT - 1;
    Frenet_plan no_times(config, 0.02);
    Require(no_times.SpatialDomainSamplingPaths(5, 0.8, 0, 0, 0, 0, 7, true).empty(), "Empty stopping time grid");
}

template <typename Function>
double MedianMilliseconds(Function sample)
{
    sample(); // Warm up allocations and the worker pool.
    std::array<double, 5> times;
    for (auto& time : times) {
        const auto begin = std::chrono::steady_clock::now();
        const auto paths = sample();
        const auto end = std::chrono::steady_clock::now();
        Require(!paths.empty(), "Benchmark produced no paths");
        time = std::chrono::duration<double, std::milli>(end - begin).count();
    }
    std::sort(times.begin(), times.end());
    return times[times.size() / 2];
}

int main(int argc, char** argv)
{
    try {
        auto config = Configuration();
        Check(config);
        CheckDistanceRanking();
        CheckInitialAcceleration();
        auto uneven = config;
        uneven.MAX_ROAD_WIDTH = 1.25;
        uneven.D_ROAD_W = 0.7;
        uneven.SMALL_SPEED = 0.35;
        uneven.MAX_SPEED = 1.7;
        uneven.D_T_S = 0.4;
        uneven.MINT = 1.25;
        uneven.MAXT = 3.5;
        uneven.DT = 0.07;
        Check(uneven);
        CheckStopping(config);
        CheckStopping(config, 0.4);
        CheckStopping(config, -0.4);
        CheckStopping(uneven);
        CheckStoppingEdges();
        auto tied = uneven;
        tied.KJ = tied.KT = tied.KJD = tied.KS = tied.KDE = tied.KSE = tied.KLAT = tied.KLON = tied.KEFF = 0;
        Check(tied);
        auto empty = config;
        empty.MAXT = empty.MINT - 1;
        Check(empty);
        empty = config;
        empty.MAX_SPEED = empty.SMALL_SPEED - 0.1;
        Check(empty);
        auto single = config;
        single.MAX_ROAD_WIDTH = 0;
        single.MAX_SPEED = single.SMALL_SPEED;
        single.MAXT = single.MINT;
        Check(single);
        std::cout << "PASS: exact serial equivalence with 1/2/4 threads, repeated runs, tied costs, fractional grids, empty grids, and one candidate\n";
        std::cout << "PASS: stopping boundary conditions, parallel determinism, endpoint interpolation, stationary holds, and invalid stop targets\n";
        if (argc > 1 && std::string(argv[1]) == "--benchmark") {
            Frenet_plan planner(config, 0.02);
            const auto serial = MedianMilliseconds([&] { return SerialSampling(config, 5.0, 0.8, 0.0, 0.15, 0.01, -0.002); });
            std::cout << "Candidates: " << SerialSampling(config, 5.0, 0.8, 0.0, 0.15, 0.01, -0.002).size()
                      << ", serial median: " << serial << " ms\n";
            for (const std::size_t threads : {1, 2, 4, 8, 16}) {
                tbb::global_control limit(tbb::global_control::max_allowed_parallelism, threads);
                const auto parallel = MedianMilliseconds([&] { return planner.SpatialDomainSamplingPaths(5.0, 0.8, 0.0, 0.15, 0.01, -0.002); });
                std::cout << threads << " thread(s): " << parallel << " ms, speedup " << serial / parallel << "x\n";
            }
        }
        return 0;
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
