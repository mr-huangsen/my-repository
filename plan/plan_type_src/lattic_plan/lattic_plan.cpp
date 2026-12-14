#include "lattic_plan/lattic_plan.hpp"
#include <tbb/parallel_for.h>
#include <utility>
#include <algorithm>
#include <array>
#include <limits>
#define M_PI 3.14159265358979323846

namespace
{
double nowSeconds()
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}
double norm_angle(double angle)
{
    angle = std::fmod (angle,2*M_PI);
    angle = angle > M_PI ? (angle - 2*M_PI):angle;
    angle = angle < -M_PI ? (angle + 2*M_PI):angle;
    return angle;
}

struct SLBoundary {
    double min_s = std::numeric_limits<double>::infinity();
    double max_s = -std::numeric_limits<double>::infinity();
    double min_l = std::numeric_limits<double>::infinity();
    double max_l = -std::numeric_limits<double>::infinity();
};

bool ProjectToSL(double x, double y, const LocalTrajectory& reference, double& s, double& l)
{
    double closest_distance = std::numeric_limits<double>::infinity();
    bool found = false;
    for (std::size_t i = 0; i + 1 < reference.size(); ++i) {
        const auto& a = reference[i];
        const auto& b = reference[i + 1];
        const double dx = b.x - a.x, dy = b.y - a.y;
        const double length_squared = dx * dx + dy * dy;
        if (length_squared <= 1e-12) {
            continue;
        }
        const double raw_ratio = ((x - a.x) * dx + (y - a.y) * dy) / length_squared;
        const double ratio = std::clamp(raw_ratio, 0.0, 1.0);
        const double error_x = x - a.x - ratio * dx;
        const double error_y = y - a.y - ratio * dy;
        const double distance = error_x * error_x + error_y * error_y;
        if (distance < closest_distance) {
            closest_distance = distance;
            // 车身可伸出局部参考线端点，端部沿切线外推，避免 s 被截断。
            const double projection_ratio = (i == 0 && raw_ratio < 0.0) ||
                                            (i + 2 == reference.size() && raw_ratio > 1.0)
                                                ? raw_ratio : ratio;
            s = a.s + projection_ratio * (b.s - a.s);
            l = (dx * (y - a.y) - dy * (x - a.x)) / std::sqrt(length_squared);
            found = true;
        }
    }
    return found && std::isfinite(s) && std::isfinite(l);
}

bool BoxSLBoundary(const OBB& box, const LocalTrajectory& reference, SLBoundary& boundary)
{
    const auto add = [&](double x, double y) {
        double s, l;
        if (!ProjectToSL(x, y, reference, s, l)) {
            return false;
        }
        boundary.min_s = std::min(boundary.min_s, s);
        boundary.max_s = std::max(boundary.max_s, s);
        boundary.min_l = std::min(boundary.min_l, l);
        boundary.max_l = std::max(boundary.max_l, l);
        return true;
    };
    if (!add(box.center.x, box.center.y)) {
        return false;
    }
    const double c = std::cos(box.rotation), s = std::sin(box.rotation);
    const std::array<std::pair<double, double>, 4> corners = {{
        {-box.halfExtents.x, -box.halfExtents.y}, {box.halfExtents.x, -box.halfExtents.y},
        {box.halfExtents.x, box.halfExtents.y}, {-box.halfExtents.x, box.halfExtents.y}}};
    for (std::size_t edge = 0; edge < corners.size(); ++edge) {
        const auto& a = corners[edge];
        const auto& b = corners[(edge + 1) % corners.size()];
        const int intervals = std::max(1, static_cast<int>(std::ceil(
            std::hypot(b.first - a.first, b.second - a.second) / 0.2)));
        // 曲线上四角投影不能完整描述车身，因此同时采样矩形边缘。
        for (int i = 0; i < intervals; ++i) {
            const double ratio = static_cast<double>(i) / intervals;
            const double local_x = a.first + ratio * (b.first - a.first);
            const double local_y = a.second + ratio * (b.second - a.second);
            if (!add(box.center.x + c * local_x - s * local_y,
                     box.center.y + s * local_x + c * local_y)) {
                return false;
            }
        }
    }
    return true;
}

double CruiseDistanceCost(const Eigen::VectorXd& s, double weight)
{
    // 只计算本条轨迹的纵向进度，避免零距离或负进度导致除零或负代价。
    const double progress = s(s.size() - 1) - s(0);
    return weight * (10.0 / std::max(progress, 1e-6));
}

bool IsForwardStop(double distance, double speed, double accel, double duration)
{
    // 令 u=t/T，停车五次曲线的速度为 (1-u)^2 * (speed + b*u + c*u^2)。
    // 初速非负，还需检查二次项在右端点和区间内极小值处的符号。
    const double b = 2.0 * speed + accel * duration;
    const double c = 30.0 * distance / duration - 15.0 * speed - 2.5 * accel * duration;
    if (speed + b + c < -1e-10) {
        return false;
    }
    if (c > 0.0 && b < 0.0 && -b < 2.0 * c) {
        return speed - b * b / (4.0 * c) >= -1e-10;
    }
    return true;
}

bool Overlaps(const SLBoundary& a, const SLBoundary& b)
{
    return a.min_s <= b.max_s && b.min_s <= a.max_s &&
           a.min_l <= b.max_l && b.min_l <= a.max_l;
}

}

Frenet_plan::Frenet_plan(LatticConfig l_c, double con_cyc)
{
    MAX_SPEED = l_c.MAX_SPEED; 
    MAX_SPEED_LAT = l_c.MAX_SPEED_LAT; 
    MAX_ACCEL = l_c.MAX_ACCEL;  
    MAX_CURVATURE = l_c.MAX_CURVATURE;  
    MAX_ROAD_WIDTH = l_c.MAX_ROAD_WIDTH; 
    D_ROAD_W = l_c.D_ROAD_W;  
    DT = l_c.DT;  
    MAXT = l_c.MAXT;  
    MINT = l_c.MINT;  
    TARGET_SPEED = l_c.TARGET_SPEED; 
    D_T_S = l_c.D_T_S; 
    SMALL_SPEED = l_c.SMALL_SPEED;
    DS = l_c.DS;  
    MAXS = l_c.MAXS;  
    MINS = l_c.MINS;  
    DTIME = l_c.DTIME;
    // cost weights
    KJ = l_c.KJ;
    KT = l_c.KT;
    KJD = l_c.KJD;
    KS = l_c.KS;
    KDE = l_c.KDE;
    KSE = l_c.KSE;
    KLAT = l_c.KLAT;
    KLON = l_c.KLON;
    KCAC = l_c.KCAC;
    KEFF = l_c.KEFF;
    sample_type = l_c.sample_type;
    dt = con_cyc;
}

LocalTrajectory Frenet_plan::run(FrenetPathPoint s_p,LocalTrajectory ref_line,LocalTrajectory left_bound, 
    LocalTrajectory right_bound, ObstacleGroup obstacle_group)
{
    std::vector<double> x, y;
    x.resize(ref_line.size());
    y.resize(ref_line.size());
    for (size_t i = 0; i < ref_line.size(); i++)
    {
        x.at(i) = ref_line[i].x;
        y.at(i) = ref_line[i].y;
    }   
    double t1 = nowSeconds();
    auto path = generate_target_course(x,y);
    LOG_INFO("generate_target_course time : {}", (nowSeconds() - t1));
    auto start_point = frenet_change::CalcFrenet(s_p,path);
    if(std::isnan(start_point.s_d) || std::isnan(start_point.l) || std::isnan(start_point.l_ds) ||
        std::isnan(start_point.l_dds) || std::isnan(start_point.s))
        {
            LocalTrajectory t_path;
            t_path.clear();
            LOG_ERROR("start point is nan!");
            return t_path;
        }
    LOG_INFO("start_point.s_d: {}, start_point.s_dd: {}, start_point.l: {}, start_point.l_ds: {}, start_point.l_dds: {}, start_point.s: {}",
        start_point.s_d,
        start_point.s_dd,
        start_point.l,
        start_point.l_ds,
        start_point.l_dds,
        start_point.s);
    LOG_INFO("frenet_change time : {}", (nowSeconds() - t1));
    auto& csp = std::get<4>(path);

    return frenet_optimal_planning(csp, start_point, left_bound, right_bound, obstacle_group, smooth_path);
}

std::tuple<std::vector<double>, std::vector<double>, std::vector<double>, std::vector<double>, Spline2D>
Frenet_plan::generate_target_course(std::vector<double> &x, std::vector<double> &y){
    double t1 = nowSeconds();
    auto csp = Spline2D(x, y);
    LOG_INFO("Spline2D time : {}", (nowSeconds() - t1));
    std::vector<double> rx;
    std::vector<double>ry;
    std::vector<double> ryaw;
    std::vector<double> rk;
    // 同一次采样同时保存可视化/碰撞投影用的参考线，沿用样条的 s 参数。
    smooth_path.clear();
    for(double i_s = 0; i_s < csp.s.at(csp.s.size() - 1); i_s += 0.2){
        auto ixy = csp.CalcPosition(i_s);
        auto ix = ixy.first;
        auto iy = ixy.second;
        rx.push_back(ix);
        ry.push_back(iy);
        ryaw.push_back(csp.CalcYaw(i_s));
        rk.push_back(csp.CalcCurvature(i_s));
        smooth_path.emplace_back();
        auto& point = smooth_path.back();
        point.x = ix;
        point.y = iy;
        point.s = i_s;
        point.yaw = ryaw.back();
        point.cur = rk.back();
    }
    // 原有 Frenet 转换数组保持不变；共享参考线补齐样条端点用于轮廓投影。
    const double end_s = csp.s.back();
    const auto end_xy = csp.CalcPosition(end_s);
    smooth_path.emplace_back();
    auto& endpoint = smooth_path.back();
    endpoint.x = end_xy.first;
    endpoint.y = end_xy.second;
    endpoint.s = end_s;
    endpoint.yaw = csp.CalcYaw(end_s);
    endpoint.cur = csp.CalcCurvature(end_s);
    return std::make_tuple(rx, ry, ryaw, rk, csp);
}

LocalTrajectory Frenet_plan::frenet_optimal_planning(Spline2D& csp,Position start_point,
    LocalTrajectory left_bound, LocalTrajectory right_bound, ObstacleGroup obstacle_group,
    const LocalTrajectory& reference_line){
    double t1 = nowSeconds();
    auto fplist = this->path_sample(start_point);
    double generate_frenet_paths_time = nowSeconds();
    LOG_INFO("generate_frenet_paths time : {}", (nowSeconds() - t1));

    auto op_path = get_optimal_path(fplist, csp, left_bound, right_bound, obstacle_group, reference_line, start_point.time);
    double get_optimal_path_time = nowSeconds();
    LOG_INFO("get_optimal_path time : {}", (nowSeconds() - generate_frenet_paths_time));

    LocalTrajectory result_path;
    Position temp_point;
    if(op_path.valid == true)
    {
        for(int i = 0 ;i < op_path.x.size();i++)
        {
            const double relative_time = op_path.t.size() == op_path.x.size()
                                             ? op_path.t(i) : i * 0.02;
            temp_point.time = start_point.time + relative_time * 1e6;
            temp_point.x = op_path.x(i);
            temp_point.y = op_path.y(i);
            temp_point.yaw = op_path.yaw(i);
            temp_point.cur = op_path.c(i);
            temp_point.v = op_path.v(i);
            temp_point.a = op_path.a(i);
            // 拼接点会再次经 Cartesian2Frenet 投影，保留切向和法向加速度。
            const double normal_accel = temp_point.v * temp_point.v * temp_point.cur;
            const double cos_yaw = std::cos(temp_point.yaw);
            const double sin_yaw = std::sin(temp_point.yaw);
            temp_point.ax = temp_point.a * cos_yaw - normal_accel * sin_yaw;
            temp_point.ay = temp_point.a * sin_yaw + normal_accel * cos_yaw;
            result_path.emplace_back(temp_point);
        }
    }else
    {
        LOG_ERROR("NO valid path!");
        result_path.clear();
    }
    LOG_INFO("result_path time : {}", (nowSeconds() - get_optimal_path_time));
    return result_path;
}

std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost> Frenet_plan::path_sample(Position start_point)
{
    if (!std::isfinite(start_point.s_dd)) {
        LOG_ERROR("Invalid initial Frenet acceleration: {}", start_point.s_dd);
        return {};
    }
    // 纵向多项式描述 s(t)，初始加速度取沿参考线的 s_dd。
    if (sample_type == 1) //横纵向独立采样，在组合
    {
        return SpatialDomainIndependentSamplingPaths(
            start_point.s, start_point.s_d, start_point.s_dd,
            start_point.l, start_point.l_ds, start_point.l_dds);
    }
    if (sample_type == 2) //时间域采样，阿克曼小车一般不使用
    {
        return TimeDomainSamplingPaths(
            start_point.s, start_point.s_d, start_point.s_dd,
            start_point.l, start_point.l_d, start_point.l_dd);
    }
    //横向基于纵向采样，阿克曼小车一般使用
    return SpatialDomainSamplingPaths(
        start_point.s, start_point.s_d, start_point.s_dd,
        start_point.l, start_point.l_ds, start_point.l_dds);
}

std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>
Frenet_plan::SpatialDomainSamplingPaths(
    double s0, double c_speed, double c_accel,
    double c_d, double c_d_d, double c_d_dd,
    double stop_s_end, bool is_stop)
{
    // stop_s_end 是参考线上的绝对 Frenet s，停车只支持向前到达目标点。
    if (is_stop && (!std::isfinite(stop_s_end) || !std::isfinite(s0) ||
                    !std::isfinite(c_speed) || !std::isfinite(c_accel) || c_speed < 0.0 || stop_s_end < s0 ||
                    !(DT > 0.0) || !(MINT > 0.0) || !std::isfinite(DT))) {
        return {};
    }
    // 保留原有浮点累加方式和采样顺序，避免并行化改变候选集合。
    std::vector<double> lateral_samples, speed_samples, time_samples;
    for (double di = 0.0 - MAX_ROAD_WIDTH; di <= MAX_ROAD_WIDTH; di += D_ROAD_W) {
        lateral_samples.push_back(di);
    }
    if (!is_stop) {
        for (double tv = SMALL_SPEED; tv <= MAX_SPEED; tv += D_T_S) {
            speed_samples.push_back(tv);
        }
    }
    for (double Ti = MINT; Ti <= MAXT; Ti += 1) {
        time_samples.push_back(Ti);
    }
    if (lateral_samples.empty() || (!is_stop && speed_samples.empty()) || time_samples.empty()) {
        return {};
    }

    if (is_stop) {
        const double stopping_distance = stop_s_end - s0;
        if (stopping_distance == 0.0) {
            if (c_speed != 0.0) {
                return {}; // 已到停车点但仍在运动，无法生成不越过目标点的前向轨迹。
            }
            // 已停稳时保持当前位置，避免对零长度空间区间求解五次曲线。
            c_accel = 0.0;
            lateral_samples.assign(1, c_d);
        }
        std::vector<std::vector<Frenet_path>> stop_batches(lateral_samples.size());
        tbb::parallel_for(std::size_t{0}, stop_batches.size(), [&](std::size_t index) {
            const double di = lateral_samples[index];
            auto& batch = stop_batches[index];
            batch.reserve(time_samples.size());
            for (const double Ti : time_samples) {
                if (!IsForwardStop(stopping_distance, c_speed, c_accel, Ti)) {
                    continue;
                }
                quintic_polynomial lon_qp(s0, c_speed, c_accel, stop_s_end, 0.0, 0.0, Ti);
                quintic_polynomial lat_qp;
                if (stopping_distance == 0.0) {
                    lat_qp.set_param(c_d, 0.0, 0.0, 0.0, 0.0, 0.0);
                } else {
                    lat_qp = quintic_polynomial(c_d, c_d_d, c_d_dd, di, 0.0, 0.0, s0, stop_s_end);
                }

                auto& fp = batch.emplace_back();
                fp.trajectory_type = TrajectoryType::Stop;
                const int count = static_cast<int>(std::ceil(Ti / DT)) + 1;
                fp.t.resize(count);
                fp.s.resize(count);
                fp.s_d.resize(count);
                fp.s_dd.resize(count);
                fp.s_ddd.resize(count);
                fp.d.resize(count);
                fp.d_d.resize(count);
                fp.d_dd.resize(count);
                fp.d_ddd.resize(count);
                for (int i = 0; i < count; ++i) {
                    const double t = i == count - 1 ? Ti : i * DT;
                    const double ss = lon_qp.calc_point(t);
                    fp.t(i) = t;
                    fp.s(i) = ss;
                    fp.s_d(i) = lon_qp.calc_first_derivative(t);
                    fp.s_dd(i) = lon_qp.calc_second_derivative(t);
                    fp.s_ddd(i) = lon_qp.calc_third_derivative(t);
                    fp.d(i) = lat_qp.calc_point(ss);
                    fp.d_d(i) = lat_qp.calc_first_derivative(ss);
                    fp.d_dd(i) = lat_qp.calc_second_derivative(ss);
                    fp.d_ddd(i) = lat_qp.calc_third_derivative(ss);
                }
                if (!fp.s.allFinite() || !fp.s_d.allFinite() || !fp.s_dd.allFinite() ||
                    !fp.s_ddd.allFinite() || !fp.d.allFinite() || !fp.d_d.allFinite() ||
                    !fp.d_dd.allFinite() || !fp.d_ddd.allFinite()) {
                    batch.pop_back();
                    continue;
                }
                // 显式保留终止约束，消除多项式浮点计算的末点残差。
                fp.s(count - 1) = stop_s_end;
                fp.s_d(count - 1) = 0.0;
                fp.s_dd(count - 1) = 0.0;
                fp.d(count - 1) = di;
                fp.d_d(count - 1) = 0.0;
                fp.d_dd(count - 1) = 0.0;

                const double Jp = fp.d_ddd.squaredNorm();
                const double Js = fp.s_ddd.squaredNorm();
                const double Jd = fp.d.squaredNorm();
                fp.cd = KJ * Jp + KT * Ti + KJD * Jd + KDE * di * di;
                // 停车评价平滑性和时长，不再奖励巡航目标速度或接近加速度上限。
                fp.cv = KJ * Js + KT * Ti;
                fp.cf = KLAT * fp.cd + KLON * fp.cv;
                fp.lat_line = lat_qp;
                fp.lon_line_5 = lon_qp;
            }
        });

        std::vector<Frenet_path> storage;
        storage.reserve(stop_batches.size() * time_samples.size());
        std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>
            stop_frenet_paths(CompareCost{}, std::move(storage));
        for (const auto& batch : stop_batches) {
            for (const auto& path : batch) {
                stop_frenet_paths.push(path);
            }
        }
        return stop_frenet_paths;
    }

    // 每个任务独占一组横向偏移/目标速度，不在线程间共享可变轨迹或优先队列。
    std::vector<std::vector<Frenet_path>> batches(lateral_samples.size() * speed_samples.size());
    std::vector<Frenet_path> queue_storage;
    queue_storage.reserve(batches.size() * time_samples.size());
    std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>
        frenet_paths(CompareCost{}, std::move(queue_storage));
    tbb::parallel_for(std::size_t{0}, batches.size(), [&](std::size_t index) {
        const double di = lateral_samples[index / speed_samples.size()];
        const double tv = speed_samples[index % speed_samples.size()];
        auto& batch = batches[index];
        batch.reserve(time_samples.size());
        for (const double Ti : time_samples) {
            auto& fp = batch.emplace_back();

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

            auto c_eff = pow((MAX_ACCEL - fp.s_dd.array().abs().maxCoeff()),2);
            // square of diff from target speed
            auto ds = pow((TARGET_SPEED - fp.s_d[fp.s_d.size() - 1]),2);
            auto dd = pow(fp.d[fp.d.size() -1], 2);

            fp.cd = KJ * Jp + KT * Ti + KJD * Jd + KDE * dd;
            fp.cv = KJ * Js + KT * Ti + KSE * ds + KEFF * c_eff + CruiseDistanceCost(fp.s, KS);
            fp.cf = KLAT * fp.cd + KLON * fp.cv;

            fp.lat_line.set_param(lat_qp.a0, lat_qp.a1, lat_qp.a2, lat_qp.a3, lat_qp.a4, lat_qp.a5);
            fp.lon_line_4.set_param(lon_qp.a0, lon_qp.a1, lon_qp.a2, lon_qp.a3, lon_qp.a4);
        }
    });

    // 按原 di/tv/Ti 顺序入队，保留等代价候选的既有排序行为。
    for (const auto& batch : batches) {
        for (const auto& path : batch) {
            frenet_paths.push(path);
        }
    }
    return frenet_paths;
}

std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>
Frenet_plan::SpatialDomainIndependentSamplingPaths(
    double s0, double c_speed, double c_accel,
    double c_d, double c_d_d, double c_d_dd)
{
    std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost> frenet_paths;
    //  generate path to each offset goal
    std::vector<quintic_polynomial> lat_qp_path;
    for(double di = 0.0 - MAX_ROAD_WIDTH; di < MAX_ROAD_WIDTH; di += D_ROAD_W){
        for(int Si = MINS; Si <=  MAXS; Si +=  DS)
        {
            auto lat_qp = quintic_polynomial(c_d, c_d_d, c_d_dd, di, 0.0, 0.0, s0, s0+Si);
            lat_qp_path.emplace_back(lat_qp);
        }
    }
    for(double tv = SMALL_SPEED; tv <= TARGET_SPEED ; tv += D_T_S){
        // (Velocity keeping)
        for(double Ti = MINT; Ti <= MAXT; Ti += 2){
            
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

            for(int j = 0; j < lat_qp_path.size(); j++)
            {
                for(int i = 0; i < fp.t.size(); ++i){
                    fp.s(i) = lon_qp.calc_point(fp.t(i));
                    fp.d(i) = lat_qp_path[j].calc_point(fp.s(i));
                
                    fp.s_d(i) = lon_qp.calc_first_derivative(fp.t(i));
                    fp.d_d(i) = lat_qp_path[j].calc_first_derivative(fp.s(i));
                
                    fp.s_dd(i) = lon_qp.calc_second_derivative(fp.t(i));
                    fp.d_dd(i) = lat_qp_path[j].calc_second_derivative(fp.s(i));
                
                    fp.s_ddd(i) = lon_qp.calc_third_derivative(fp.t(i));   
                    fp.d_ddd(i) = lat_qp_path[j].calc_third_derivative(fp.s(i)); 


                    fp.lat_line.set_param(lat_qp_path[j].a0, lat_qp_path[j].a1, lat_qp_path[j].a2, lat_qp_path[j].a3, lat_qp_path[j].a4, lat_qp_path[j].a5);
                    fp.lon_line_4.set_param(lon_qp.a0, lon_qp.a1, lon_qp.a2, lon_qp.a3, lon_qp.a4);
                }    

                    auto Jp = (fp.d_ddd.array() * fp.d_ddd.array()).matrix().sum();
                    auto Js = (fp.s_ddd.array() * fp.s_ddd.array()).matrix().sum();
                    // square of diff from target speed
                    auto ds = pow((TARGET_SPEED - fp.s_d[fp.s_d.size() - 1]),2);

                    fp.cd = KJ * Jp + KT * Ti + KDE * pow(fp.d[fp.d.size() -1], 2);
                    fp.cv = KJ * Js + KT * Ti + KSE * ds + CruiseDistanceCost(fp.s, KS);
                    fp.cf = KLAT * fp.cd + KLON * fp.cv;
                    
                    
              
                    frenet_paths.push(fp);
            }
        }
    }
    return frenet_paths;
}

std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost>
Frenet_plan::TimeDomainSamplingPaths(
    double s0, double c_speed, double c_accel,
    double c_d, double c_d_d, double c_d_dd)
{
    std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost> frenet_paths;
    //  generate path to each offset goal
    for(double di = 0.0 - MAX_ROAD_WIDTH; di < MAX_ROAD_WIDTH; di += D_ROAD_W){
//        std::cout << "start path\n";
        //  Lateral motion planning
        for(double Ti = MINT; Ti < MAXT; Ti += 2){
            Frenet_path fp = Frenet_path();
            fp.t.resize(static_cast<int> (ceil(Ti/DT)));

            fp.d.resize(static_cast<int> (ceil(Ti/DT)));
            fp.d_d.resize(static_cast<int> (ceil(Ti/DT)));
            fp.d_dd.resize(static_cast<int> (ceil(Ti/DT)));
            fp.d_ddd.resize(static_cast<int> (ceil(Ti/DT)));
            fp.s.resize(static_cast<int> (ceil(Ti/DT)));
            fp.s_d.resize(static_cast<int> (ceil(Ti/DT)));
            fp.s_dd.resize(static_cast<int> (ceil(Ti/DT)));
            fp.s_ddd.resize(static_cast<int> (ceil(Ti/DT)));

            auto lat_qp = quintic_polynomial(c_d, c_d_d, c_d_dd, di, 0.0, 0.0, Ti);
            for(auto i_t = std::make_pair(0, 0.0); i_t.first < static_cast<int>(ceil(Ti/DT)) && i_t.second < Ti; ++i_t.first, i_t.second += DT) {
                fp.t(i_t.first) = i_t.second;
            }
			///
			//std::cout << "Ti / DT: " << Ti / DT << std::endl;
			//std::cout << "ceil of Ti / DT:" << ceil(Ti / DT) << std::endl;
			//std::cout << "fp.t.size: " << fp.t.size() << std::endl;
			//std::cout << std::endl;
			///
            for(int i = 0; i < fp.t.size(); ++i)
                fp.d(i) = lat_qp.calc_point(fp.t(i));
            for(int i = 0; i < fp.t.size(); ++i)
                fp.d_d(i) = lat_qp.calc_first_derivative(fp.t(i));
            for(int i = 0; i < fp.t.size(); ++i)
                fp.d_dd(i) = lat_qp.calc_second_derivative(fp.t(i));
            for(int i = 0; i < fp.t.size(); ++i)
                fp.d_ddd(i) = lat_qp.calc_third_derivative(fp.t(i));

            // Longitudinal motion planning (Velocity keeping)
            for(double tv = SMALL_SPEED; tv <= TARGET_SPEED ; tv += D_T_S){
                auto tfp = fp;
                auto lon_qp = quartic_polynomial(s0, c_speed, c_accel, tv, 0.0, Ti);
                //std::cout << "fp.t.size(): " << fp.t.size() << std::endl;
                for(int i = 0; i < fp.t.size(); ++i)
                    tfp.s(i) = lon_qp.calc_point(fp.t(i));
                for(int i = 0; i < fp.t.size(); ++i)
                    tfp.s_d(i) = lon_qp.calc_first_derivative(fp.t(i));
                for(int i = 0; i < fp.t.size(); ++i)
                    tfp.s_dd(i) = lon_qp.calc_second_derivative(fp.t(i));
                for(int i = 0; i < fp.t.size(); ++i)
                    tfp.s_ddd(i) = lon_qp.calc_third_derivative(fp.t(i));

                auto Jp = (tfp.d_ddd.array() * tfp.d_ddd.array()).matrix().sum();
                auto Js = (tfp.s_ddd.array() * tfp.s_ddd.array()).matrix().sum();
                // square of diff from target speed
                auto ds = pow((TARGET_SPEED - tfp.s_d[tfp.s_d.size() - 1]),2);
                
                tfp.cd = KJ * Jp + KT * Ti + KDE * pow(tfp.d[tfp.d.size() -1], 2);
                tfp.cv = KJ * Js + KT * Ti + KSE * ds + CruiseDistanceCost(tfp.s, KS);
                tfp.cf = KLAT * tfp.cd + KLON * tfp.cv;

                tfp.lat_line = lat_qp;
                tfp.lon_line_4 = lon_qp;
                frenet_paths.push(tfp);
            }
        }
    }
    return frenet_paths;
}
Frenet_path Frenet_plan::get_optimal_path(std::priority_queue<Frenet_path, std::vector<Frenet_path>, CompareCost> fplist, Spline2D& csp,
    LocalTrajectory left_bound, LocalTrajectory right_bound, ObstacleGroup obstacle_group,
    const LocalTrajectory& reference_line, std::optional<std::uint64_t> trajectory_start_time)
    {
        auto bestpath = Frenet_path();        
        while (!fplist.empty())
        {
            auto path = fplist.top();
            double t1 = nowSeconds();
            path = trajectory_interp(path);
            if(calc_global_paths(path, csp))
            {
                double calc_global_paths_time = nowSeconds();
                if(check_paths(path, left_bound, right_bound, obstacle_group, reference_line, trajectory_start_time))
                {
                    bestpath  =  path;
                    LOG_INFO("get optimal_path!");
                    break;
                }
            }else{
                bestpath.valid = false;
                break;
            }
            
            fplist.pop();
        }
        if(fplist.empty())
        {
            bestpath.valid = false;
        }
        return bestpath;
                
    }

Frenet_path Frenet_plan::trajectory_interp(Frenet_path &path)
{
    if (this->sample_type == 0 && path.trajectory_type == TrajectoryType::Stop) {
        Frenet_path result;
        result.trajectory_type = TrajectoryType::Stop;
        result.cd = path.cd;
        result.cv = path.cv;
        result.cf = path.cf;
        result.lat_line = path.lat_line;
        result.lon_line_5 = path.lon_line_5;
        if (path.t.size() < 2 || !(dt > 0.0) || !std::isfinite(dt)) {
            result.valid = false;
            return result;
        }
        const double duration = path.t.tail(1)(0);
        const int count = static_cast<int>(std::ceil(duration / dt)) + 1;
        result.t.resize(count);
        result.s.resize(count);
        result.s_d.resize(count);
        result.s_dd.resize(count);
        result.d.resize(count);
        result.d_d.resize(count);
        result.d_dd.resize(count);
        for (int i = 0; i < count - 1; ++i) {
            const double t = i * dt;
            const double ss = path.lon_line_5.calc_point(t);
            result.t(i) = t;
            result.s(i) = ss;
            result.s_d(i) = path.lon_line_5.calc_first_derivative(t);
            result.s_dd(i) = path.lon_line_5.calc_second_derivative(t);
            result.d(i) = path.lat_line.calc_point(ss);
            result.d_d(i) = path.lat_line.calc_first_derivative(ss);
            result.d_dd(i) = path.lat_line.calc_second_derivative(ss);
        }
        // 最后一个时间间隔可短于 dt；保留准确的停车点和零速、零加速度。
        result.t(count - 1) = duration;
        result.s(count - 1) = path.s.tail(1)(0);
        result.s_d(count - 1) = 0.0;
        result.s_dd(count - 1) = 0.0;
        result.d(count - 1) = path.d.tail(1)(0);
        result.d_d(count - 1) = 0.0;
        result.d_dd(count - 1) = 0.0;
        return result;
    }
    int interp_point_number = DT/dt;
    Frenet_path temp_path;
    temp_path.trajectory_type = path.trajectory_type;
    temp_path.cd = path.cd;
    temp_path.cv = path.cv;
    temp_path.cf = path.cf;
    std::vector<double> times;
    int path_length = (path.t.size()-1) * (DT / dt);
    std::vector<double> ps;
    std::vector<double> ps_d;
    std::vector<double> ps_dd;
    std::vector<double> pd;
    std::vector<double> pd_d;
    std::vector<double> pd_dd;    
    for(int i = 0; i < path.t.size()-1; i++)
    {

        for(int j = 0; j < interp_point_number; j++)
        {
            double t = path.t(i) + j * dt;
            times.push_back(t);   
            if(this->sample_type == 0)
            {                        
                if(path.trajectory_type == TrajectoryType::Cruise)
                {
                    double temp_s = path.lon_line_4.calc_point(t);
                    ps.emplace_back(temp_s);
                    ps_d.emplace_back(path.lon_line_4.calc_first_derivative(t));
                    ps_dd.emplace_back(path.lon_line_4.calc_second_derivative(t));
                    pd.emplace_back(path.lat_line.calc_point(temp_s));
                    pd_d.emplace_back(path.lat_line.calc_first_derivative(temp_s));
                    pd_dd.emplace_back(path.lat_line.calc_second_derivative(temp_s));
                }else{
                    double temp_s = path.lon_line_5.calc_point(t);
                    ps.emplace_back(temp_s);
                    ps_d.emplace_back(path.lon_line_5.calc_first_derivative(t));
                    ps_dd.emplace_back(path.lon_line_5.calc_second_derivative(t));
                    pd.emplace_back(path.lat_line.calc_point(temp_s));
                    pd_d.emplace_back(path.lat_line.calc_first_derivative(temp_s));
                    pd_dd.emplace_back(path.lat_line.calc_second_derivative(temp_s));
                }
            }else{
                ps.emplace_back(path.lon_line_4.calc_point(t));
                ps_d.emplace_back(path.lon_line_4.calc_first_derivative(t));
                ps_dd.emplace_back(path.lon_line_4.calc_second_derivative(t));
                pd.emplace_back(path.lat_line.calc_point(t));
                pd_d.emplace_back(path.lat_line.calc_first_derivative(t));
                pd_dd.emplace_back(path.lat_line.calc_second_derivative(t));
            }


        }
    }
    temp_path.t = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(times.data(), times.size());
    temp_path.s = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(ps.data(), ps.size());
    temp_path.s_d = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(ps_d.data(), ps_dd.size());
    temp_path.s_dd = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(ps_dd.data(), ps_dd.size());
    temp_path.d = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(pd.data(), pd.size());
    temp_path.d_d = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(pd_d.data(), pd_d.size());
    temp_path.d_dd = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(pd_dd.data(), pd_dd.size());
    return temp_path;
}

bool Frenet_plan::calc_global_paths(Frenet_path &fp, Spline2D &csp){
        std::vector<double> fpx;
        std::vector<double> fpy;
        std::vector<double> fpyaw;
        std::vector<double> fpc;
        std::vector<double> fpv;
        std::vector<double> fpa;
        for(int i = 0; i < fp.s.size(); ++i){   
            if(fp.s(i) < fp.s[0] || fp.s(i) > fp.s[fp.s.size() - 1])  
                 LOG_INFO("fp.s(i): {}", fp.s(i));

            auto ixy_pair = csp.CalcPosition(fp.s(i));
            if(std::isnan(ixy_pair.first)){
				return false;
            }
            auto iyaw = csp.CalcYaw(fp.s(i));   
                     
            auto fx = ixy_pair.first + fp.d(i) * cos(iyaw + M_PI / 2.0);
            auto fy = ixy_pair.second + fp.d(i) * sin(iyaw + M_PI / 2.0);
            fpx.push_back(fx);
            fpy.push_back(fy);
            if(this->sample_type == 0)
            {
                auto icur = csp.CalcCurvature(fp.s(i));
                auto dyaw = atan2(fp.d_d(i), 1 - icur * fp.d(i));            
                auto fyaw = norm_angle(dyaw + iyaw);
                double dkappa = 0.0;
                auto Krd = 1 - icur * fp.d(i);
                auto fc = ((fp.d_dd(i) + (icur * fp.d_d(i) + dkappa * fp.d(i)) * tan(dyaw)) * cos(dyaw) * cos(dyaw) / Krd + icur) * cos(dyaw) / Krd;
                auto fv = std::hypot(fp.s_d(i) * Krd , fp.s_d(i) * fp.d_d(i));
                auto fa = fp.s_dd(i) * Krd / cos(dyaw) + 
                            fp.s_d(i) * fp.s_d(i) / cos(dyaw) * (fp.d_d(i) * (fc * Krd / cos(dyaw) - icur) - 
                        icur * fp.d_d(i) - dkappa * fp.d(i));            
                fpyaw.push_back(fyaw);
                fpc.push_back(fc);
                fpv.push_back(fv);
                fpa.push_back(fa);
            }else{

                auto icur = csp.CalcCurvature(fp.s(i));
                double dl_p;
                if(fp.s_d(i) < 1e-5)
                {
                    dl_p = 0;
                }else{
                    dl_p = fp.d_d(i) / fp.s_d(i);
                }
                
                auto dyaw = atan2(dl_p, 1 - icur * fp.d(i));     

                auto fyaw = norm_angle(dyaw + iyaw);
                double dkappa = 0.0;
                auto Krd = 1 - icur * fp.d(i);
                auto fc = ((fp.d_dd(i) + (icur * dl_p + dkappa * fp.d(i)) * tan(dyaw)) * cos(dyaw) * cos(dyaw) / Krd + icur) * cos(dyaw) / Krd;
                auto fv = std::hypot(fp.s_d(i) * Krd , fp.d_d(i));
                auto fa = fp.s_dd(i) * Krd / cos(dyaw) + 
                            fp.s_d(i) * fp.s_d(i) / cos(dyaw) * (dl_p * (fc * Krd / cos(dyaw) - icur) - 
                        icur * dl_p - dkappa * fp.d(i));            
                fpyaw.push_back(fyaw);
                fpc.push_back(fc);
                fpv.push_back(fv);
                fpa.push_back(fa);
            }
            

        }
        fp.x = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpx.data(), fpx.size());
        fp.y = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpy.data(), fpy.size());
        
        fp.yaw = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpyaw.data(), fpyaw.size());
        fp.c = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpc.data(), fpc.size());
        fp.v = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpv.data(), fpv.size());
        fp.a = Eigen::Map<Eigen::VectorXd, Eigen::Unaligned>(fpa.data(), fpa.size());
        return true;        
}

bool Frenet_plan::check_paths(Frenet_path& fp, const LocalTrajectory& left_bound,
    const LocalTrajectory& right_bound, const ObstacleGroup& obstacle_group,
    const LocalTrajectory& reference_line, std::optional<std::uint64_t> trajectory_start_time){    
    
    // 负初始加速度可能使低速巡航曲线短暂倒退，不能用全局速度的模掩盖反向运动。
    if (fp.s_d.minCoeff() < -1e-8 || fp.s_d.maxCoeff() > MAX_SPEED)
        return false;
    // if(fp.d_d.maxCoeff()> MAX_SPEED_LAT)
    //     return false;
    if(fp.s_dd.array().abs().maxCoeff() > MAX_ACCEL)
        return false;    
    if(fp.c.array().abs().maxCoeff() > MAX_CURVATURE)
        return false;
    if(!check_collision(fp, obstacle_group, reference_line, trajectory_start_time))
        return false;
    if(!check_over_bound(fp, left_bound, right_bound))
        return false;
    return true;
}

bool Frenet_plan::check_collision(const Frenet_path& fp, const ObstacleGroup& obstacle_group,
                                  const LocalTrajectory& reference_line,
                                  std::optional<std::uint64_t> trajectory_start_time)
{
    if (obstacle_group.empty()) {
        return true;
    }
    const auto count = fp.x.size();
    if (count == 0 || fp.y.size() != count || fp.yaw.size() != count ||
        !fp.x.allFinite() || !fp.y.allFinite() || !fp.yaw.allFinite()) {
        return false;
    }
    const bool has_dynamic = std::any_of(obstacle_group.begin(), obstacle_group.end(),
                                        [](const auto& obstacle) { return obstacle.type == dynamic_obs; });
    if (has_dynamic) {
        if (reference_line.size() < 2 || fp.t.size() != count || fp.s.size() != count ||
            fp.d.size() != count || !fp.t.allFinite() || !fp.s.allFinite() || !fp.d.allFinite()) {
            LOG_ERROR("SLT collision check requires reference line and matching t/s/l arrays");
            return false;
        }
        for (Eigen::Index i = 0; i < count; ++i) {
            if (fp.t(i) < 0.0 || (i > 0 && fp.t(i) <= fp.t(i - 1))) {
                return false;
            }
        }
    }

    OBB car;
    car.halfExtents.x = 1.1; // 保持当前静态 OBB 检测使用的车辆尺寸。
    car.halfExtents.y = 0.9;
    std::vector<SLBoundary> ego_boundaries(static_cast<std::size_t>(count));
    std::vector<bool> ego_boundary_ready(static_cast<std::size_t>(count), false);
    for (const auto& obstacle : obstacle_group) {
        if (obstacle.type != dynamic_obs) {
            // 静态障碍物及未知类型沿用最近点 + OBB 的检测方式。
            Eigen::Index closest = 0;
            double min_distance = std::numeric_limits<double>::infinity();
            for (Eigen::Index i = 0; i < count; ++i) {
                const double distance = std::hypot(fp.x(i) - obstacle.center.x,
                                                   fp.y(i) - obstacle.center.y);
                if (distance < min_distance) {
                    min_distance = distance;
                    closest = i;
                }
            }
            car.center.x = fp.x(closest);
            car.center.y = fp.y(closest);
            car.rotation = fp.yaw(closest);
            if (obb_check->isOBBColliding(car, obstacle)) {
                LOG_INFO("Static OBB collision, obstacle: {}", obstacle.id);
                return false;
            }
            continue;
        }
        if (!obstacle.velocity.allFinite()) {
            return false;
        }
        double observation_age = 0.0;
        if (trajectory_start_time && obstacle.observation_time) {
            observation_age = (static_cast<double>(*trajectory_start_time) -
                               static_cast<double>(*obstacle.observation_time)) / 1e6;
        }
        const double combined_radius = std::hypot(car.halfExtents.x, car.halfExtents.y) +
                                       std::hypot(obstacle.halfExtents.x, obstacle.halfExtents.y);
        for (Eigen::Index i = 0; i < count; ++i) {
            // 匀速模型：预测包围盒中心，朝向和尺寸不变，不使用加速度。
            const double prediction_time = observation_age + fp.t(i);
            OBB predicted = obstacle;
            predicted.center.x += obstacle.velocity.x() * prediction_time;
            predicted.center.y += obstacle.velocity.y() * prediction_time;
            // 外接圆分离时可直接排除，避免远处障碍物反复进行 SL 投影。
            if (std::hypot(fp.x(i) - predicted.center.x, fp.y(i) - predicted.center.y) > combined_radius) {
                continue;
            }
            car.center.x = fp.x(i);
            car.center.y = fp.y(i);
            car.rotation = fp.yaw(i);
            const auto index = static_cast<std::size_t>(i);
            if (!ego_boundary_ready[index]) {
                if (!BoxSLBoundary(car, reference_line, ego_boundaries[index])) {
                    return false;
                }
                // 纳入采样器已有的 s/l 中心，保持与候选的坐标定义一致。
                auto& boundary = ego_boundaries[index];
                boundary.min_s = std::min(boundary.min_s, fp.s(i));
                boundary.max_s = std::max(boundary.max_s, fp.s(i));
                boundary.min_l = std::min(boundary.min_l, fp.d(i));
                boundary.max_l = std::max(boundary.max_l, fp.d(i));
                ego_boundary_ready[index] = true;
            }
            SLBoundary obstacle_boundary;
            if (!BoxSLBoundary(predicted, reference_line, obstacle_boundary)) {
                return false;
            }
            if (Overlaps(ego_boundaries[index], obstacle_boundary)) {
                LOG_INFO("Dynamic SLT collision, obstacle: {}, relative time: {}", obstacle.id, fp.t(i));
                return false;
            }
        }
    }
    return true;
}

bool Frenet_plan::check_over_bound(Frenet_path &fp, LocalTrajectory left_bound, LocalTrajectory right_bound)
{
    OBB temp_point;
    for(int i = 0;i<fp.x.size();i++)
    {
        temp_point.center.x = fp.x(i);
        temp_point.center.y = fp.y(i);
        temp_point.rotation = fp.yaw(i);
        temp_point.halfExtents.x = 1.1;//车半长
        temp_point.halfExtents.y = 0.9;//车半宽
        if(obb_check->isVehicleCrossingLaneBoundary(temp_point,left_bound))
        {
            return false;//越界，检查没有通过
        }
        if(obb_check->isVehicleCrossingLaneBoundary(temp_point,right_bound))
        {
            return false;//越界，检查没有通过
        }
    }
    
    return true;
}


// quintic_polynomial class
quintic_polynomial::quintic_polynomial(){
    this->a0 = 0.0;
    this->a1 = 0.0;
    this->a2 = 0.0;
    this->a3 = 0.0;
    this->a4 = 0.0;
    this->a5 = 0.0;
}
quintic_polynomial::~quintic_polynomial(){}
quintic_polynomial::quintic_polynomial(double xs, double vxs, double axs, double xe, double vxe, double axe, double start_T, double end_T)
{
    this->xs = xs;
    this->vxs = vxs;
    this->axs = axs;
    this->xe = xe;
    this->vxe = vxe;
    this->axe = axe;
    
    MatrixXd A(6,6);
    A << pow(start_T,0), pow(start_T,1), pow(start_T, 2), pow(start_T,3), pow(start_T,4), pow(start_T, 5),
         0, pow(start_T,0), 2*pow(start_T, 1), 3*pow(start_T,2), 4*pow(start_T,3), 5*pow(start_T, 4),
         0, 0, 2*pow(start_T, 0), 2*3*pow(start_T,1), 3*4*pow(start_T,2), 4*5*pow(start_T, 3),
         pow(end_T,0), pow(end_T,1), pow(end_T, 2), pow(end_T,3), pow(end_T,4), pow(end_T, 5),
         0, pow(end_T,0), 2*pow(end_T, 1), 3*pow(end_T,2), 4*pow(end_T,3), 5*pow(end_T, 4),
         0, 0, 2*pow(end_T, 0), 2*3*pow(end_T,1), 3*4*pow(end_T,2), 4*5*pow(end_T, 3);
    VectorXd b(6);
    b << xs, vxs, axs, xe, vxe, axe;
    VectorXd x = A.colPivHouseholderQr().solve(b);
    this->a0 = x(0);
    this->a1 = x(1);
    this->a2 = x(2);
    this->a3 = x(3);
    this->a4 = x(4);
    this->a5 = x(5);

}   
void quintic_polynomial::set_param(double b1, double b2, double b3, double b4, double b5, double b6)
{
    this->a0 = b1;
    this->a1 = b2;
    this->a2 = b3;
    this->a3 = b4;
    this->a4 = b5;
    this->a5 = b6;
}
quintic_polynomial::quintic_polynomial(double xs, double vxs, double axs, double xe, double vxe, double axe, double T){
    // calc coefficient of quintic polynomial
    this->xs = xs;
    this->vxs = vxs;
    this->axs = axs;
    this->xe = xe;
    this->vxe = vxe;
    this->axe = axe;

    this->a0 = xs;
    this->a1 = vxs;
    this->a2 = axs / 2.0;

    MatrixXd A(3,3);
    A << pow(T,3), pow(T,4), pow(T, 5),
    3 * pow(T, 2), 4 * pow(T, 3), 5 * pow(T, 4),
    6 * T, 12 * pow(T, 2), 20 * pow(T, 3);
//    std::cout << "A: " << std::endl << A << std::endl;
//    std::cout << "A.size(): " << A.rows() << ",  " << A.cols() << std::endl;

    VectorXd b(3);
    b << xe - this->a0 - this->a1 * T - this->a2 * pow(T, 2),
            vxe - this->a1 - this->a2 * T * 2,
            axe - this->a2 * 2;
//    std::cout << "b: " << std::endl << b << std::endl;
//    std::cout << "b size(): " << b.size() << std::endl;
//    if(A.determinant() != 0)
//        std::cout << "A is nonsingular\n";
    VectorXd x = A.colPivHouseholderQr().solve(b);

    this->a3 = x(0);
    this->a4 = x(1);
    this->a5 = x(2);
}

double quintic_polynomial::calc_point(double t){
    auto xt = this->a0 + this->a1 * t + this->a2 * pow(t, 2) + this->a3 * pow(t, 3) + this->a4 * pow(t, 4) + this->a5 * pow(t, 5);
    return xt;
}

double quintic_polynomial::calc_first_derivative(double t) {
    auto xt = this->a1 + 2* this->a2 * t + 3 * this->a3 * pow(t, 2) + 4* this->a4 * pow(t, 3) + 5* this->a5 * pow(t, 4);
    return xt;
}

double quintic_polynomial::calc_second_derivative(double t){
    auto xt = 2* this->a2 + 6 * this->a3 * t + 12* this->a4 * pow(t, 2) + 20* this->a5 * pow(t, 3);
    return xt;
}

double quintic_polynomial::calc_third_derivative(double t){
    auto xt = 6 * this->a3 + 24* this->a4 * t + 60* this->a5 * pow(t, 2);
    return xt;
}


// quartic_polynomial class

quartic_polynomial::quartic_polynomial(){
    this->a0 = 0.0;
    this->a1 = 0.0;
    this->a2 = 0.0;
    this->a3 = 0.0;
    this->a4 = 0.0;
   
}
quartic_polynomial::~quartic_polynomial(){}

quartic_polynomial::quartic_polynomial(double xs, double vxs, double axs, double vxe, double axe, double T) {
    this->xs = xs;
    this->vxs = vxs;
    this->axs = axs;
    this->vxe = vxe;
    this->axe = axe;

    this->a0 = xs;
    this->a1 = vxs;
    this->a2 = axs / 2.0;

    MatrixXd A(2, 2);
    A << 3 * pow(T, 2), 4 * pow(T, 3),
            6 * T, 12 * pow(T, 2);

    VectorXd v(2);
    v << vxe - this->a1 - 2 * this->a2 * T,
            axe - 2 * this->a2;
    VectorXd x = A.colPivHouseholderQr().solve(v);
    this->a3 = x(0);
    this->a4 = x(1);
}
void quartic_polynomial::set_param(double b1, double b2, double b3, double b4, double b5)
{
    this->a0 = b1;
    this->a1 = b2;
    this->a2 = b3;
    this->a3 = b4;
    this->a4 = b5;
    
}
double quartic_polynomial::calc_point(double t){
        auto xt = this->a0 + this->a1 * t + this->a2 * pow(t, 2) + this->a3 * pow(t, 3) + this->a4 * pow(t, 4);
        return xt;
}

double quartic_polynomial::calc_first_derivative(double t){
    auto xt = this->a1 + 2 * this->a2 * t + 3 * this->a3 * pow(t, 2) + 4 * this->a4 * pow(t, 3);
    return xt;
}

double quartic_polynomial::calc_second_derivative(double t) {
    auto xt = 2 * this->a2 + 6 * this->a3 * t + 12 * this->a4 * pow(t, 2);
    return xt;
}

double quartic_polynomial::calc_third_derivative(double t) {
    auto xt = 6 * this->a3 + 24 * this->a4 * t;
    return xt;
}

Frenet_path::Frenet_path()
    : cd(0.0), cv(0.0), cf(0.0), trajectory_type(TrajectoryType::Cruise), valid(true)
{
}
Frenet_path::~Frenet_path() {}

Frenet_path::Frenet_path(const Frenet_path& fp){
    this->t = fp.t;
    this->d = fp.d;
    this->d_d = fp.d_d;
    this->d_dd = fp.d_dd;
    this->d_ddd = fp.d_ddd;
    this->s = fp.s;
    this->s_d = fp.s_d;
    this->s_dd = fp.s_dd;
    this->s_ddd = fp.s_ddd;
    this->cd = fp.cd;
    this->cv = fp.cv;
    this->cf = fp.cf;

    this->x = fp.x;
    this->y = fp.y;
    this->yaw = fp.yaw;
    this->ds = fp.ds;
    this->c = fp.c;
    this->v = fp.v;
    this->a = fp.a;
    this->valid = fp.valid;

    this->lat_line = fp.lat_line;
    this->lon_line_4 = fp.lon_line_4;
    this->lon_line_5 = fp.lon_line_5;
    this->trajectory_type = fp.trajectory_type;
}
